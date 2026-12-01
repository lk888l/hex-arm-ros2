//! Minimal six-drive CANopen plant. Decode the configured wire mapping so the
//! action test observes the actual PDO bytes, independently of the SDK report.
use async_trait::async_trait;
use can_transport::{CanBus, CanCapabilities, CanFilter, CanFrame, CanIoError, CanRx};
use hex_meow_motor::{
    meow_motor::{factory_crc16, PRODUCT_CODE_4342, VENDOR_ID},
    types::MotorIdentity,
};
use serde::Serialize;
use std::{
    collections::HashMap,
    fs::File,
    io::BufWriter,
    path::Path,
    sync::{Arc, Mutex},
    time::{Duration, SystemTime, UNIX_EPOCH},
};
use tokio::sync::broadcast;

#[derive(Default)]
struct Drive {
    nmt: u8,
    mode: u8,
    position_rev: f64,
    objects: HashMap<(u16, u8), Vec<u8>>,
}

impl Drive {
    fn new(id: u8) -> Self {
        let mut drive = Self {
            nmt: 127,
            ..Self::default()
        };
        let identity = MotorIdentity {
            node_id: id,
            vendor_id: VENDOR_ID,
            product_code: PRODUCT_CODE_4342,
            revision_number: 1,
            serial_number: id.into(),
            product_name: None,
        };
        let mut calibration = [0x0106_0000, 1, 0, 0x3800, 0, 0, 0];
        calibration[0] |= u32::from(factory_crc16(&identity, &calibration));
        for (index, sub, value) in [
            (0x1018, 1, VENDOR_ID),
            (0x1018, 2, PRODUCT_CODE_4342),
            (0x1018, 3, 1),
            (0x1018, 4, u32::from(id)),
            (0x2001, 2, 1_000_000),
            (0x2001, 3, 4_000_000),
        ] {
            drive
                .objects
                .insert((index, sub), value.to_le_bytes().to_vec());
        }
        for (index, sub, value) in [
            (0x4001, 0, 7),
            (0x2001, 0, 4),
            (0x2001, 1, id),
            (0x2001, 4, 1),
        ] {
            drive.objects.insert((index, sub), vec![value]);
        }
        for (i, word) in calibration.iter().enumerate() {
            drive
                .objects
                .insert((0x4001, i as u8 + 1), word.to_le_bytes().to_vec());
        }
        drive.objects.insert((0x1008, 0), b"test".to_vec());
        drive.objects.insert((0x453f, 0), vec![0; 2]);
        drive
            .objects
            .insert((0x4576, 0), 31.6_f32.to_le_bytes().to_vec());
        drive
    }

    fn sdo(&mut self, request: &[u8]) -> [u8; 8] {
        let index = u16::from_le_bytes([request[1], request[2]]);
        let sub = request[3];
        let mut reply = [0; 8];
        reply[1..4].copy_from_slice(&request[1..4]);
        if request[0] == 0x40 {
            let value = if (index, sub) == (0x4402, 0) {
                vec![self.mode]
            } else {
                self.objects
                    .get(&(index, sub))
                    .cloned()
                    .unwrap_or_else(|| vec![0; 4])
            };
            reply[0] = 0x43 | ((4 - value.len()) as u8) << 2;
            reply[4..4 + value.len()].copy_from_slice(&value);
        } else {
            assert!(matches!(request[0], 0x23 | 0x27 | 0x2b | 0x2f));
            let len = 4 - usize::from((request[0] >> 2) & 3);
            self.objects
                .insert((index, sub), request[4..4 + len].to_vec());
            if (index, sub) == (0x4401, 0) {
                self.mode = request[4];
            }
            reply[0] = 0x60;
        }
        reply
    }

    fn decode(&self, sub: u8, code: u16, max_code: u16) -> f64 {
        let bound = |sub| {
            let bytes = self.objects[&(0x4103, sub)].as_slice().try_into().unwrap();
            f64::from(f32::from_le_bytes(bytes))
        };
        let min = bound(sub);
        min + f64::from(code) / f64::from(max_code) * (bound(sub + 1) - min)
    }
}

#[derive(Serialize)]
struct Sample {
    time_s: f64,
    q_rev: [f64; 6],
    dq_rev_s: [f64; 6],
}

pub struct MemoryArm {
    host: u16,
    input: broadcast::Sender<CanFrame>,
    drives: Mutex<[Drive; 6]>,
    gr80: Option<Mutex<Drive>>,
    trace: Mutex<Vec<Sample>>,
}

impl MemoryArm {
    pub fn new(host: u8, retained_limits: Option<[u16; 6]>) -> Arc<Self> {
        let drives = std::array::from_fn(|i| {
            let mut drive = Drive::new(i as u8 + 1);
            if let Some(caps) = retained_limits {
                drive
                    .objects
                    .insert((0x4572, 0), caps[i].to_le_bytes().to_vec());
            }
            drive
        });
        Arc::new(Self {
            host: host.into(),
            input: broadcast::channel(2048).0,
            drives: Mutex::new(drives),
            gr80: retained_limits.map(|_| Mutex::new(Drive::new(15))),
            trace: Mutex::new(Vec::new()),
        })
    }
    fn publish(&self, id: u16, data: &[u8], fd: bool) {
        let frame = if fd {
            CanFrame::new_fd(id, data, true)
        } else {
            CanFrame::new_data(id, data)
        };
        let _ = self.input.send(frame.unwrap());
    }
    pub async fn publish_feedback(self: Arc<Self>) {
        let start = std::time::Instant::now();
        let mut interval = tokio::time::interval(Duration::from_millis(2));
        interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            interval.tick().await;
            if self.gr80.is_some() {
                self.publish(0x70f, &[127], false);
            }
            let stamp = (start.elapsed().as_micros() as u16).to_le_bytes();
            for (i, d) in self.drives.lock().unwrap().iter().enumerate() {
                let id = i as u16 + 1;
                self.publish(0x700 + id, &[d.nmt], false);
                if d.nmt == 5 {
                    let mut pdo = [0; 8];
                    pdo[..4].copy_from_slice(
                        &((d.position_rev * 16777216.).round() as i32).to_le_bytes(),
                    );
                    pdo[4..6].copy_from_slice(&stamp);
                    self.publish(0x180 + id, &pdo, true);
                    self.publish(0x280 + id, &[d.mode, 0, 0, 30, 0, 30, 0], true);
                }
            }
        }
    }
    pub fn write_trace(&self, path: &Path) -> anyhow::Result<()> {
        serde_json::to_writer(
            BufWriter::new(File::create(path)?),
            &*self.trace.lock().unwrap(),
        )?;
        Ok(())
    }
}

struct Receiver(CanFilter, broadcast::Receiver<CanFrame>);
#[async_trait]
impl CanRx for Receiver {
    async fn recv(&mut self) -> Result<CanFrame, CanIoError> {
        loop {
            let frame = self.1.recv().await.map_err(|_| CanIoError::Disconnected)?;
            if self.0.matches(&frame) {
                return Ok(frame);
            }
        }
    }
    fn try_recv(&mut self) -> Result<Option<CanFrame>, CanIoError> {
        while let Ok(frame) = self.1.try_recv() {
            if self.0.matches(&frame) {
                return Ok(Some(frame));
            }
        }
        Ok(None)
    }
}

#[async_trait]
impl CanBus for MemoryArm {
    fn capabilities(&self) -> CanCapabilities {
        CanCapabilities {
            fd: true,
            max_dlen: 64,
        }
    }
    async fn subscribe(&self, filter: CanFilter) -> Result<Box<dyn CanRx>, CanIoError> {
        Ok(Box::new(Receiver(filter, self.input.subscribe())))
    }
    async fn send(&self, frame: CanFrame) -> Result<(), CanIoError> {
        let id = frame.id().raw() as u16;
        let data = frame.data();
        let mut drives = self.drives.lock().unwrap();
        match id {
            0 => {
                let state = match data[0] {
                    0x80 => 127,
                    1 => 5,
                    cmd => panic!("unexpected NMT {cmd}"),
                };
                drives[usize::from(data[1] - 1)].nmt = state;
                self.publish(0x700 + u16::from(data[1]), &[state], false);
            }
            0x601..=0x606 => {
                if self.gr80.is_some() && data[1..4] == [0x72, 0x45, 0] {
                    assert_eq!(data[0], 0x40, "GUI launch rewrote a retained drive ceiling");
                }
                let reply = drives[usize::from(id - 0x601)].sdo(data);
                self.publish(id - 0x80, &reply, false);
            }
            0x60f => {
                assert_eq!(data[0], 0x40, "GUI launch wrote to the passive GR80");
                let gr80 = self.gr80.as_ref().expect("no GR80 on this fixture");
                let reply = gr80.lock().unwrap().sdo(data);
                self.publish(0x58f, &reply, false);
            }
            i if i == 0x700 + self.host => assert_eq!(data, &[5]),
            i if i == 0x280 + self.host => {
                assert_eq!(data.len(), 6);
                for (drive, mode) in drives.iter_mut().zip(data) {
                    drive.mode = *mode;
                }
            }
            i if i == 0x180 + self.host => {
                assert_eq!(data.len(), 48);
                let mut sample = Sample {
                    time_s: SystemTime::now()
                        .duration_since(UNIX_EPOCH)
                        .unwrap()
                        .as_secs_f64(),
                    q_rev: [0.; 6],
                    dq_rev_s: [0.; 6],
                };
                for (i, (drive, lane)) in drives.iter_mut().zip(data.chunks_exact(8)).enumerate() {
                    sample.q_rev[i] =
                        drive.decode(4, u16::from_le_bytes([lane[6], lane[7]]), 65535);
                    sample.dq_rev_s[i] =
                        drive.decode(6, u16::from_le_bytes([lane[4], lane[5]]) >> 4, 4095);
                    if drive.mode != 0 {
                        drive.position_rev = sample.q_rev[i];
                    }
                }
                self.trace.lock().unwrap().push(sample);
            }
            _ => panic!("unexpected CAN output {id:#x}"),
        }
        Ok(())
    }
}
