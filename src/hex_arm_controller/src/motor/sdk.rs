//! Firefly Meow adaptation through the hex-arm SDK.
use super::{FeedbackSnapshot, JointFeedback, MotorBackend, MotorIdentitySnapshot, DOF};
use crate::conversion::{
    motor_kd_to_ros, motor_kp_to_ros, motor_position_to_ros, motor_torque_to_ros,
    motor_velocity_to_ros, MotorTarget, RosTarget,
};
use crate::discovery::observe_membership;
use crate::profile::{
    BusTransport, HardwareProfile, JointProfile, MeowPdAllocation, MotorProtocol,
};
use crate::socketcan_preflight::{preflight_socketcan, validate_runtime_socketcan};
use anyhow::{anyhow, ensure, Context, Result};
use async_trait::async_trait;
use can_transport::{socketcan::SocketCanBus, CanBus, CanFilter, CanId};
use hex_arm::hardware::{
    ArmBus, AxisControl, BusConfig, Direction, ExternalReference, FrictionOptions, Servo,
};
use hex_meow_motor::cia402::{CompressedMitMapping, PdoProfile};
use hex_meow_motor::meow_motor::{MeowMotorLiveState, MeowMotorLogic, MeowMotorMode};
use parking_lot::RwLock;
use std::{
    array,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, OnceLock,
    },
    time::{Duration, Instant},
};
use tokio::sync::{mpsc, oneshot};
use tokio::task::JoinHandle;

#[derive(Clone, Copy)]
struct Calibration {
    factor: f64,
    peak_nm: f64,
    drive_limit: u16,
}

impl Calibration {
    fn select_factor(joint: &JointProfile, factory: Option<f64>) -> Result<f64> {
        let factor = factory
            .or(joint.measured_raw_nm_per_nm_if_factory_missing)
            .with_context(|| {
                format!(
                    "{} has no valid factory torque record or measured installation factor",
                    joint.name
                )
            })?;
        ensure!(
            factor.is_finite() && factor > 0.0,
            "{} has an invalid torque factor",
            joint.name
        );
        Ok(factor)
    }
    fn validate_target(
        &self,
        joint: &JointProfile,
        map: CompressedMitMapping,
        target: &MotorTarget,
    ) -> Result<()> {
        let checked = |v: f64, lo: f32, hi: f32| (f64::from(lo)..=f64::from(hi)).contains(&v);
        let ff = f64::from(target.torque_nm) * self.factor;
        ensure!(
            checked(ff, map.torque_min, map.torque_max)
                && checked(
                    target.position_rev.into(),
                    map.position_min,
                    map.position_max
                )
                && checked(
                    target.velocity_rev_s.into(),
                    map.velocity_min,
                    map.velocity_max
                )
                && checked(
                    f64::from(target.kp_nm_rev) * self.factor,
                    map.kp_min,
                    map.kp_max
                )
                && checked(
                    f64::from(target.kd_nm_s_rev) * self.factor,
                    map.kd_min,
                    map.kd_max
                ),
            "{} reference exceeds the calibrated compressed MIT range",
            joint.name
        );
        // The encoder truncates a 12-bit lane. Include one full torque code's
        // uncertainty in both the feed-forward reserve and the effective PD limit.
        let wire_bound = ff.abs() + f64::from(map.torque_max - map.torque_min) / 4095.0;
        let ff_permille = (wire_bound * 1000.0 / self.peak_nm).ceil();
        let reserve =
            (ff_permille * (1.0 + joint.meow_torque_budget.feedforward_reserve_ratio)).ceil();
        let total = f64::from(joint.torque_permille);
        let pd = f64::from(joint.kp_kd_torque_permille);
        let available_pd = match joint.meow_torque_budget.pd_allocation {
            MeowPdAllocation::Fixed => {
                ensure!(
                    reserve + pd <= total,
                    "{} lacks reviewed PD/feed-forward reserve",
                    joint.name
                );
                pd
            }
            MeowPdAllocation::Remaining => pd.min(total - reserve),
        };
        ensure!(
            ff_permille <= f64::from(self.drive_limit),
            "{} feed-forward exceeds the drive ceiling",
            joint.name
        );
        // |effective PD| = |applied total - feed-forward| <= drive ceiling + |FF|.
        ensure!(
            f64::from(self.drive_limit) + ff_permille <= available_pd,
            "{} independent PD cap cannot be guaranteed by this shared MIT drive ceiling",
            joint.name
        );
        Ok(())
    }
}

struct Observation {
    states: [Option<MeowMotorLiveState>; DOF],
    sdk_fresh: [bool; DOF],
    enabled: bool,
}

impl Default for Observation {
    fn default() -> Self {
        Self {
            states: array::from_fn(|_| None),
            sdk_fresh: [false; DOF],
            enabled: false,
        }
    }
}

struct Shared {
    profile: Arc<HardwareProfile>,
    transport: Arc<dyn CanBus>,
    config: BusConfig,
    identities: RwLock<Vec<MotorIdentitySnapshot>>,
    calibration: RwLock<Option<[Calibration; DOF]>>,
    axes: OnceLock<Vec<AxisControl>>,
    observation: RwLock<Observation>,
    failed: AtomicBool,
    auto_gravity: AtomicBool,
}

enum Operation {
    Initialize,
    Rescan,
    Enable(ExternalReference),
    Send(ExternalReference, (u64, u64), Option<[f32; 3]>),
    Disable,
    Clear,
    Shutdown,
}

type Request = (Operation, oneshot::Sender<Result<()>>);

pub struct MeowBackend {
    shared: Arc<Shared>,
    commands: mpsc::Sender<Request>,
    monitors: Vec<JoinHandle<()>>,
}

impl Drop for MeowBackend {
    fn drop(&mut self) {
        for task in &self.monitors {
            task.abort();
        }
        // Closing the final sender wakes the worker, which shuts the bus down.
    }
}

impl MeowBackend {
    pub async fn open(profile: Arc<HardwareProfile>) -> Result<Self> {
        let interface = profile.bus.interface.clone();
        let expected = profile
            .bus
            .expected_link
            .as_ref()
            .context("SocketCAN expected_link is required")?;
        let baseline = preflight_socketcan(&interface, expected)?;
        let transport = Arc::new(SocketCanBus::open(&interface)?);
        let mut backend = Self::with_bus(profile, transport)?;
        let shared = backend.shared.clone();
        backend.monitors.push(tokio::spawn(async move {
            let mut timer = tokio::time::interval(Duration::from_secs(1));
            loop {
                timer.tick().await;
                let interface = interface.clone();
                let baseline = baseline.clone();
                let check = tokio::task::spawn_blocking(move || {
                    validate_runtime_socketcan(&interface, &baseline)
                });
                if !matches!(
                    tokio::time::timeout(Duration::from_millis(500), check).await,
                    Ok(Ok(Ok(())))
                ) {
                    shared.failed.store(true, Ordering::Release);
                    break;
                }
            }
        }));
        Ok(backend)
    }

    /// The hardware and in-memory integration paths use the same SDK worker.
    pub fn with_bus(profile: Arc<HardwareProfile>, transport: Arc<dyn CanBus>) -> Result<Self> {
        ensure!(
            profile.bus.protocol == MotorProtocol::Meow
                && profile.bus.transport == BusTransport::SocketCan,
            "shared Meow MIT requires SocketCAN"
        );
        ensure!(
            profile.joints.len() == DOF && matches!(profile.controller.loop_hz, 500 | 1000),
            "expected six axes and a 500 or 1000 Hz servo"
        );
        let mut config = BusConfig::firefly_y6(None);
        config.host_id = profile.bus.heartbeat_node_id;
        config.arm_nodes = profile.joints.iter().map(|j| j.node_id).collect();
        config.profile =
            PdoProfile::from_event_timer_ms((1000 / profile.controller.loop_hz) as u16)?;
        ensure!(
            transport.capabilities().fd && transport.capabilities().max_dlen >= 48,
            "six shared MIT lanes require CAN FD"
        );
        if let Some(caps) = profile.bus.shared_mit_drive_limit_permille {
            for (cap, j) in caps.into_iter().zip(&profile.joints) {
                ensure!(
                    cap > 0 && cap <= j.torque_permille,
                    "{} shared MIT drive limit exceeds the reviewed torque ceiling",
                    j.name
                );
            }
        }
        let shared = Arc::new(Shared {
            profile,
            transport,
            config,
            identities: RwLock::new(Vec::new()),
            calibration: RwLock::new(None),
            axes: OnceLock::new(),
            observation: RwLock::new(Observation::default()),
            failed: AtomicBool::new(false),
            auto_gravity: AtomicBool::new(false),
        });
        let (commands, rx) = mpsc::channel(1);
        tokio::spawn(shared.clone().worker(rx));
        let monitor = shared.clone();
        let monitor = tokio::spawn(async move {
            // Observe bus membership independently of the SDK's configured joint set.
            let mut rx = match monitor
                .transport
                .subscribe(CanFilter::standard(0x700, 0x780))
                .await
            {
                Ok(rx) => rx,
                Err(e) => {
                    tracing::error!(%e,"heartbeat monitor failed");
                    monitor.failed.store(true, Ordering::Release);
                    return;
                }
            };
            while let Ok(frame) = rx.recv().await {
                if let CanId::Standard(id) = frame.id() {
                    let node = (id & 0x7f) as u8;
                    if node != monitor.config.host_id
                        && !monitor.config.arm_nodes.contains(&node)
                        && !monitor.profile.bus.auxiliary_node_ids.contains(&node)
                    {
                        tracing::error!(node, "unexpected CAN heartbeat");
                        break;
                    }
                }
            }
            monitor.failed.store(true, Ordering::Release);
        });
        Ok(Self {
            shared,
            commands,
            monitors: vec![monitor],
        })
    }

    async fn call(&self, op: Operation) -> Result<()> {
        let (tx, rx) = oneshot::channel();
        self.commands
            .send((op, tx))
            .await
            .map_err(|_| anyhow!("SDK worker has exited"))?;
        rx.await.context("SDK worker exited during operation")?
    }
}

impl Shared {
    async fn verify_gui_jaw(&self) -> Result<()> {
        let Some(gui) = &self.profile.gui_gr80 else {
            return Ok(());
        };
        let timeout = Some(Duration::from_millis(200));
        let bus = self.transport.as_ref();
        use hex_meow_motor::canopen::sdo;
        let mode = sdo::upload_u8(bus, 15, 0x4402, 0, timeout).await?;
        let raw = sdo::upload_u32(bus, 15, 0x4564, 0, timeout).await? as i32;
        let rev = f64::from(raw) / f64::from(1 << 24);
        let q = gui.jaw_rad_per_rev.mul_add(rev, gui.jaw_offset_rad);
        // Same GR80 endpoint allowance as hex-arm ToolEncoder::project_gripper.
        let tolerance = 0.005_f64.max(gui.jaw_rad_per_rev.abs() / f64::from(1 << 24));
        ensure!(
            mode == 0 && (-0.266 - tolerance..=tolerance).contains(&q),
            "GR80 must be disabled with its encoder in the calibrated stroke before arm activation"
        );
        Ok(())
    }

    fn installation_factor(&self, i: usize, factory: Option<f64>) -> Result<f64> {
        let manual = self.profile.gui_gr80.as_ref().and_then(|gui| gui.factor[i]);
        Calibration::select_factor(&self.profile.joints[i], manual.or(factory))
    }

    async fn verify_gui_drive_limits(&self) -> Result<()> {
        if self.profile.gui_gr80.is_some() {
            for (i, &id) in self.config.arm_nodes.iter().enumerate() {
                let actual = hex_meow_motor::canopen::sdo::upload_u16(
                    self.transport.as_ref(),
                    id,
                    0x4572,
                    0,
                    Some(Duration::from_millis(250)),
                )
                .await?;
                ensure!(
                    actual == self.drive_limit(i),
                    "node {id} GUI drive ceiling changed"
                );
            }
        }
        Ok(())
    }

    fn drive_limit(&self, index: usize) -> u16 {
        self.profile
            .bus
            .shared_mit_drive_limit_permille
            .map_or(self.profile.joints[index].torque_permille, |limits| {
                limits[index]
            })
    }

    fn check_budget(&self, targets: &[MotorTarget; DOF]) -> Result<()> {
        let calibration = self.calibration.read();
        let calibration = calibration
            .as_ref()
            .context("missing initialized SDK calibration")?;
        for (i, target) in targets.iter().enumerate() {
            calibration[i].validate_target(&self.profile.joints[i], self.config.mapping, target)?;
        }
        Ok(())
    }

    fn reference(&self, joints: &[RosTarget], auto: bool) -> ExternalReference {
        ExternalReference {
            position_rad: joints.iter().map(|v| f64::from(v.position_rad)).collect(),
            velocity_rad_s: joints.iter().map(|v| f64::from(v.velocity_rad_s)).collect(),
            kp_nm_per_rad: Some(joints.iter().map(|v| f64::from(v.kp_nm_rad)).collect()),
            kd_nm_s_per_rad: Some(joints.iter().map(|v| f64::from(v.kd_nm_s_rad)).collect()),
            feedforward_nm: (!auto)
                .then(|| joints.iter().map(|v| f64::from(v.torque_nm)).collect()),
            valid_until: Instant::now() + self.profile.command_watchdog(),
        }
    }

    fn explicit_reference(&self, targets: [MotorTarget; DOF]) -> Result<ExternalReference> {
        self.check_budget(&targets)?;
        let joints = array::from_fn::<_, DOF, _>(|i| {
            let t = targets[i];
            let j = &self.profile.joints[i];
            RosTarget {
                position_rad: motor_position_to_ros(t.position_rev, j),
                velocity_rad_s: motor_velocity_to_ros(t.velocity_rev_s, j),
                torque_nm: motor_torque_to_ros(t.torque_nm, j),
                kp_nm_rad: motor_kp_to_ros(t.kp_nm_rev, j),
                kd_nm_s_rad: motor_kd_to_ros(t.kd_nm_s_rev, j),
            }
        });
        Ok(self.reference(&joints, false))
    }

    fn gravity_cap(&self, index: usize) -> f32 {
        let j = &self.profile.joints[index];
        if j.gravity_compensation_scale == 0.0 {
            return 0.0;
        }
        j.gravity_compensation_limit_nm
            .unwrap_or(j.limits.torque_nm)
    }

    fn diagnostic_sample(
        checked: hex_arm::Result<MeowMotorLiveState>,
        raw: impl FnOnce() -> hex_arm::Result<MeowMotorLiveState>,
    ) -> (Option<MeowMotorLiveState>, bool) {
        match checked {
            Ok(state) => (Some(state), true),
            Err(_) => (raw().ok(), false),
        }
    }
    fn observe(
        &self,
        enabled: bool,
        mut node: impl FnMut(u8) -> (Option<MeowMotorLiveState>, bool),
    ) {
        let mut observation = self.observation.write();
        observation.enabled = enabled;
        for (i, id) in self.config.arm_nodes.iter().enumerate() {
            let (state, valid) = node(*id);
            observation.states[i] = state;
            observation.sdk_fresh[i] = valid;
        }
    }

    fn snapshot(&self) -> FeedbackSnapshot {
        let observation = self.observation.read();
        let calibration = self.calibration.read();
        let mut result = FeedbackSnapshot {
            joints: [JointFeedback {
                position_rev: f32::NAN,
                velocity_rev_s: f32::NAN,
                torque_nm: f32::NAN,
                temperature_c: f32::NAN,
                driver_temperature_c: f32::NAN,
                motor_temperature_c: f32::NAN,
                ..Default::default()
            }; DOF],
            ..Default::default()
        };
        let oldest = |both: bool| {
            let mut earliest = Instant::now();
            for s in &observation.states {
                let conn = &s.as_ref()?.connection;
                earliest = earliest.min(conn.last_tpdo1?);
                if both {
                    earliest = earliest.min(conn.last_tpdo2?);
                }
            }
            Some(earliest)
        };
        result.oldest_tpdo1_at = oldest(false);
        result.captured_at = oldest(true);
        for (i, joint) in result.joints.iter_mut().enumerate() {
            let Some(state) = &observation.states[i] else {
                continue;
            };
            let m = &state.measurements;
            let c = &state.connection;
            let calibrated = self
                .axes
                .get()
                .zip(calibration.as_ref())
                .and_then(|(axes, c)| axes[i].feedback(state, c[i].peak_nm).ok());
            let measured_torque = calibrated
                .and_then(|joint| joint.effort_nm)
                .map(|tau| tau * f64::from(self.profile.joints[i].direction));
            *joint = JointFeedback {
                calibrated,
                position_rev: m.position.map_or(f32::NAN, |v| v.to_revolutions() as f32),
                velocity_rev_s: m.velocity_rev_per_s.unwrap_or(f64::NAN) as f32,
                torque_nm: measured_torque.unwrap_or(f64::NAN) as f32,
                temperature_c: m.motor_temp_c.unwrap_or(f32::NAN),
                driver_temperature_c: m.driver_temp_c.unwrap_or(f32::NAN),
                motor_temperature_c: m.motor_temp_c.unwrap_or(f32::NAN),
                online: c.online
                    && c.last_heartbeat
                        .is_some_and(|t| t.elapsed() <= Duration::from_millis(1500)),
                fresh: observation.sdk_fresh[i]
                    && c.last_tpdo1.zip(c.last_tpdo2).is_some_and(|(a, b)| {
                        a.min(b).elapsed() <= self.profile.feedback_timeout()
                    })
                    && m.position.is_some()
                    && m.velocity_rev_per_s.is_some_and(f64::is_finite)
                    && measured_torque.is_some_and(f64::is_finite)
                    && m.motor_temp_c.is_some_and(f32::is_finite)
                    && m.driver_temp_c.is_some_and(f32::is_finite)
                    && state.logic
                        == Some(if observation.enabled {
                            MeowMotorLogic::Enabled(MeowMotorMode::Mit)
                        } else {
                            MeowMotorLogic::Disabled
                        }),
                fault_code: m.detailed_error.filter(|code| *code != 0).or_else(|| {
                    match state.logic {
                        Some(MeowMotorLogic::Error { mode_display, .. }) => {
                            Some(0xff00 | u16::from(mode_display))
                        }
                        _ => None,
                    }
                }),
            };
        }
        result
    }

    async fn verify_membership(&self, own_heartbeat: bool) -> Result<()> {
        observe_membership(
            self.transport.as_ref(),
            &self.config.arm_nodes,
            &self.profile.bus.auxiliary_node_ids,
            self.profile
                .tip_payload
                .as_ref()
                .map(|p| p.auxiliary_node_id),
            own_heartbeat.then_some(self.config.host_id),
            Duration::from_millis(self.profile.controller.discovery_timeout_ms),
        )
        .await
    }

    async fn identify_installation(&self, bus: &mut ArmBus) -> Result<Vec<MotorIdentitySnapshot>> {
        let inventory = bus.identify_arm().await?;
        let mut snapshots = Vec::with_capacity(DOF);
        for j in &self.profile.joints {
            let info = inventory
                .iter()
                .find(|m| m.node_id == j.node_id)
                .context("SDK motor is missing")?;
            let actual = info
                .identity
                .as_ref()
                .context("missing SDK motor identity")?;
            ensure!(
                j.identity.matches(actual),
                "{} SDK identity differs from the commissioned installation",
                j.name
            );
            snapshots.push(MotorIdentitySnapshot {
                node_id: j.node_id,
                vendor_id: actual.vendor_id,
                product_code: actual.product_code,
                revision: actual.revision_number,
                serial_number: actual.serial_number,
                model: info
                    .model
                    .context("unsupported SDK motor model")?
                    .display_name()
                    .into(),
                identity_verified: true,
            });
        }
        if let Some(payload) = &self.profile.tip_payload {
            let actual = bus.read_identity(payload.auxiliary_node_id).await?;
            ensure!(
                payload.identity.matches(&actual),
                "auxiliary identity differs from the configured payload"
            );
        }
        Ok(snapshots)
    }

    async fn rescan(&self, bus: &mut ArmBus) -> Result<()> {
        let result = async {
            self.verify_membership(true).await?;
            let snapshots = self.identify_installation(bus).await?;
            *self.identities.write() = snapshots;
            Ok(())
        }
        .await;
        if result.is_err() {
            self.failed.store(true, Ordering::Release);
        }
        result
    }

    async fn initialize(&self, slot: &mut Option<ArmBus>) -> Result<()> {
        ensure!(
            !self.failed.load(Ordering::Acquire),
            "CAN membership/transport failed before SDK initialization"
        );
        ensure!(slot.is_none(), "SDK initialization already attempted");
        self.verify_membership(false).await?;
        // A GUI installation reuses the programmed 0x4572 values, including
        // when the GUI left an axis at its device setting.
        let limits: Vec<_> = self
            .config
            .arm_nodes
            .iter()
            .enumerate()
            .filter(|_| self.profile.gui_gr80.is_none())
            .map(|(i, id)| (*id, self.drive_limit(i)))
            .collect();
        ensure!(
            !self.failed.load(Ordering::Acquire),
            "CAN membership/transport changed during preflight"
        );
        *slot = Some(ArmBus::new_with_arm_torque_limits(
            self.transport.clone(),
            self.config.clone(),
            &limits,
        )?);
        let bus = slot.as_mut().expect("installed SDK bus");
        let ids = self.identify_installation(bus).await?;
        self.verify_gui_drive_limits().await?;
        let mut calibrations = Vec::with_capacity(DOF);
        for (i, id) in self.config.arm_nodes.iter().enumerate() {
            let joint = &self.profile.joints[i];
            let factory = bus.factory_calibration(*id).await?;
            let factor = self.installation_factor(i, factory.valid().map(|v| v.torque.factor))?;
            if factory.valid().is_none() {
                tracing::info!(
                    node = *id,
                    serial = joint.identity.serial_number,
                    factor,
                    "using measured installation torque calibration"
                );
            }
            let peak_nm = bus.peak_torque_nm(*id).await?;
            ensure!(
                peak_nm.is_finite() && peak_nm > 0.0,
                "invalid SDK torque peak for {}",
                joint.name
            );
            let calibration = Calibration {
                factor,
                peak_nm,
                drive_limit: self.drive_limit(i),
            };
            if self.profile.bus.shared_mit_qualified {
                let kd = self
                    .profile
                    .controller
                    .shutdown_damping
                    .as_ref()
                    .map_or(joint.default_kd, |d| d.kd_nm_s_rad[i].max(joint.default_kd));
                calibration.validate_target(
                    joint,
                    self.config.mapping,
                    &MotorTarget {
                        kp_nm_rev: joint.default_kp * std::f32::consts::TAU,
                        kd_nm_s_rev: kd * std::f32::consts::TAU,
                        ..Default::default()
                    },
                )?;
            }
            calibrations.push(calibration);
        }
        if self.profile.bus.shared_mit_qualified {
            self.profile.validate_single_turn_command_windows()?;
        }
        bus.initialize().await?;
        for (i, ((id, cal), joint)) in self
            .config
            .arm_nodes
            .iter()
            .zip(&calibrations)
            .zip(&self.profile.joints)
            .enumerate()
        {
            let latest = bus
                .cached_factory_calibration(*id)?
                .valid()
                .map(|record| record.torque.factor);
            ensure!(
                cal.factor == self.installation_factor(i, latest)?
                    && cal.peak_nm == bus.peak_torque_nm(*id).await?,
                "{} torque calibration changed during SDK initialization",
                joint.name
            );
        }
        *self.identities.write() = ids;
        *self.calibration.write() = Some(
            calibrations
                .try_into()
                .map_err(|_| anyhow!("expected six calibrated axes"))?,
        );
        self.axes
            .set(self.build_axes()?)
            .map_err(|_| anyhow!("SDK axes already initialized"))?;
        let worst_gravity = array::from_fn(|i| MotorTarget {
            torque_nm: self.gravity_cap(i),
            ..MotorTarget::default()
        });
        self.auto_gravity.store(
            self.profile
                .joints
                .iter()
                .all(|j| j.motion_feedforward.is_none())
                && self.check_budget(&worst_gravity).is_ok(),
            Ordering::Release,
        );
        self.observe(false, |id| {
            Self::diagnostic_sample(bus.checked_node_status(id), || bus.node_status(id))
        });
        Ok(())
    }

    fn build_axes(&self) -> Result<Vec<AxisControl>> {
        let cal = self.calibration.read();
        let cal = cal.as_ref().context("SDK torque calibration unavailable")?;
        Ok(self
            .profile
            .joints
            .iter()
            .zip(cal)
            .map(|(j, c)| AxisControl {
                joint: j.name.clone(),
                node_id: j.node_id,
                direction: if j.direction == 1 {
                    Direction::Positive
                } else {
                    Direction::Negative
                },
                zero_offset_rad: j.zero_offset_rad.into(),
                raw_nm_per_nm: c.factor,
                kp_nm_per_rad: j.default_kp.into(),
                kd_nm_s_per_rad: j.default_kd.into(),
            })
            .collect())
    }

    async fn enable<'a>(
        &self,
        bus: &'a mut ArmBus,
        first: &ExternalReference,
    ) -> Result<Servo<'a>> {
        ensure!(
            self.profile.bus.shared_mit_qualified,
            "physical activation requires bus.shared_mit_qualified for this installation"
        );
        ensure!(
            !self.failed.load(Ordering::Acquire),
            "CAN transport has failed"
        );
        let model = crate::payload_dynamics::load_sdk_model(&self.profile)?;
        let axes = self
            .axes
            .get()
            .context("SDK axes are not initialized")?
            .clone();
        let scale = self
            .profile
            .joints
            .iter()
            .map(|j| f64::from(j.gravity_compensation_scale))
            .collect::<Vec<_>>();
        let ff = self
            .profile
            .joints
            .iter()
            .map(|j| f64::from(j.limits.torque_nm))
            .collect::<Vec<_>>();
        let margin = self
            .profile
            .joints
            .iter()
            .map(|j| {
                f64::from(
                    j.limits.measured_position_margin_rad.max(
                        self.profile
                            .controller
                            .hand_guiding_position_margin_rad
                            .unwrap_or(0.0),
                    ),
                )
            })
            .collect::<Vec<_>>();
        self.profile.validate_single_turn_command_windows()?;
        let map = self.config.mapping;
        for (index, (joint, axis)) in self.profile.joints.iter().zip(&axes).enumerate() {
            let kd = self
                .profile
                .controller
                .shutdown_damping
                .as_ref()
                .map_or(joint.default_kd, |d| {
                    joint.default_kd.max(d.kd_nm_s_rad[index])
                });
            ensure!(
                f64::from(joint.default_kp) * std::f64::consts::TAU * axis.raw_nm_per_nm
                    <= f64::from(map.kp_max)
                    && f64::from(kd) * std::f64::consts::TAU * axis.raw_nm_per_nm
                        <= f64::from(map.kd_max),
                "{} default or stopping gains exceed the calibrated shared MIT range",
                joint.name
            );
        }
        for id in &self.config.arm_nodes {
            let state = bus.checked_node_status(*id)?;
            ensure!(
                state.logic == Some(MeowMotorLogic::Disabled)
                    && state.measurements.detailed_error == Some(0),
                "node {id} must confirm fault-free disabled state immediately before activation"
            );
        }
        self.verify_gui_drive_limits().await?;
        self.verify_gui_jaw().await?;
        let mut servo = bus
            .enable_external(model, axes, &scale, &ff, &margin, first)
            .await?;
        for j in &self.profile.joints {
            servo.set_friction_options(
                j.node_id,
                FrictionOptions {
                    scale: 0.0,
                    ..FrictionOptions::default()
                },
            )?;
        }
        Ok(servo)
    }

    async fn active(
        &self,
        servo: &mut Servo<'_>,
        rx: &mut mpsc::Receiver<Request>,
    ) -> Option<Request> {
        let mut timer = tokio::time::interval(Duration::from_secs_f64(
            1.0 / f64::from(self.profile.controller.loop_hz),
        ));
        timer.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        let gravity_caps = (0..DOF)
            .map(|i| f64::from(self.gravity_cap(i)))
            .collect::<Vec<_>>();
        let mut applied_gravity = None;
        let mut deadline = Instant::now() + self.profile.command_watchdog();
        loop {
            if self.failed.load(Ordering::Acquire) || Instant::now() >= deadline {
                self.failed.store(true, Ordering::Release);
                tracing::error!("SDK reference expired or transport failed; disabling all axes");
                return Some((Operation::Disable, oneshot::channel().0));
            }
            self.observe(true, |id| {
                Self::diagnostic_sample(servo.checked_node_status(id), || servo.node_status(id))
            });
            let request = tokio::select! {
                biased;
                request=rx.recv()=>request,
                _=timer.tick()=>continue,
            };
            match request {
                Some((Operation::Send(reference, (sequence, generation), gravity), reply)) => {
                    if let Some(vector) = gravity.filter(|vector| Some(*vector) != applied_gravity)
                    {
                        if let Err(error) = servo.set_reference_gravity(
                            hex_arm::Vector3::from(vector.map(f64::from)),
                            &gravity_caps,
                        ) {
                            let _ = reply.send(Err(error.into()));
                            continue;
                        }
                        applied_gravity = Some(vector);
                    }
                    crate::trace::record("can_send_begin", sequence, generation);
                    let result = if self.failed.load(Ordering::Acquire) {
                        Err(anyhow!("CAN transport has failed"))
                    } else {
                        tokio::time::timeout(
                            Duration::from_millis(10),
                            servo.track_reference(&reference),
                        )
                        .await
                        .context("shared MIT transmission timed out")
                        .and_then(|r| r.map(drop).map_err(Into::into))
                    };
                    if result.is_ok() {
                        deadline = reference.valid_until;
                        crate::trace::record("can_send", sequence, generation);
                    } else {
                        self.failed.store(true, Ordering::Release);
                    }
                    let _ = reply.send(result);
                }
                Some((
                    Operation::Enable(_)
                    | Operation::Initialize
                    | Operation::Rescan
                    | Operation::Clear,
                    reply,
                )) => {
                    let _ = reply.send(Err(anyhow!("operation requires a disabled SDK servo")));
                }
                other => return other,
            }
        }
    }

    async fn worker(self: Arc<Self>, mut rx: mpsc::Receiver<Request>) {
        let mut bus = None;
        let mut pending = None;
        let mut timer = tokio::time::interval(Duration::from_secs_f64(
            1.0 / f64::from(self.profile.controller.loop_hz),
        ));
        timer.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            if let Some(b) = bus.as_ref() {
                let b: &ArmBus = b;
                self.observe(false, |id| {
                    Self::diagnostic_sample(b.checked_node_status(id), || b.node_status(id))
                });
            }
            let next = match pending.take() {
                Some(cmd) => Some(cmd),
                None => tokio::select! { biased; cmd=rx.recv()=>cmd,_=timer.tick()=>continue },
            };
            let Some((operation, reply)) = next else {
                if let Some(b) = bus.as_mut() {
                    if let Err(e) = b.shutdown().await {
                        tracing::error!(%e,"SDK worker exited without confirmed shutdown");
                    }
                }
                break;
            };
            let result = match operation {
                Operation::Initialize => self.initialize(&mut bus).await,
                Operation::Rescan => match bus.as_mut() {
                    Some(b) => self.rescan(b).await,
                    None => Err(anyhow!("SDK bus is not initialized")),
                },
                Operation::Enable(first) => {
                    if let Some(b) = bus.as_mut() {
                        match self.enable(b, &first).await {
                            Ok(mut servo) => {
                                let _ = reply.send(Ok(()));
                                pending = self.active(&mut servo, &mut rx).await;
                                continue;
                            }
                            Err(e) => Err(e),
                        }
                    } else {
                        Err(anyhow!("SDK bus is not initialized"))
                    }
                }
                Operation::Send(_, _, _) => Err(anyhow!("SDK servo is disabled")),
                Operation::Clear => match bus.as_mut() {
                    Some(b) if !self.failed.load(Ordering::Acquire) => match self.rescan(b).await {
                        Ok(()) => b.clear_arm_faults().await.map_err(Into::into),
                        Err(e) => Err(e),
                    },
                    _ => Err(anyhow!(
                        "fault recovery requires an initialized, healthy transport"
                    )),
                },
                Operation::Disable => match bus.as_mut() {
                    Some(b) => {
                        let result = b.disable_arm().await;
                        if result.is_err() {
                            self.failed.store(true, Ordering::Release);
                        }
                        result.map_err(Into::into)
                    }
                    None => Ok(()),
                },
                Operation::Shutdown => {
                    let result = match bus.as_mut() {
                        Some(b) => b.shutdown().await.map_err(anyhow::Error::from).and_then(|()| {
                            ensure!(self.calibration.read().is_some(), "SDK initialization did not verify all six drives; disabled state is unconfirmed");
                            Ok(())
                        }),
                        None => Err(anyhow!("no verified SDK bus; disabled state is unconfirmed")),
                    };
                    let complete = result.is_ok();
                    let _ = reply.send(result);
                    if complete {
                        break;
                    }
                    continue;
                }
            };
            let _ = reply.send(result);
        }
    }
}

#[async_trait]
impl MotorBackend for MeowBackend {
    async fn discover(&self, refresh: bool) -> Result<Vec<MotorIdentitySnapshot>> {
        if refresh {
            self.call(Operation::Rescan).await?;
        }
        Ok(self.shared.identities.read().clone())
    }
    async fn initialize_disabled(&self) -> Result<()> {
        self.call(Operation::Initialize).await
    }
    fn validate_targets(&self, targets: [MotorTarget; DOF]) -> Result<()> {
        self.shared.check_budget(&targets)
    }
    fn measured_torque_limit_nm(&self, index: usize) -> Option<f32> {
        let c = *self.shared.calibration.read().as_ref()?.get(index)?;
        Some((c.peak_nm * f64::from(c.drive_limit) / 1000.0 / c.factor) as f32)
    }
    async fn enable_compressed_mit(&self, targets: [MotorTarget; DOF]) -> Result<()> {
        self.call(Operation::Enable(self.shared.explicit_reference(targets)?))
            .await
    }
    async fn set_targets(&self, targets: [MotorTarget; DOF]) -> Result<()> {
        self.call(Operation::Send(
            self.shared.explicit_reference(targets)?,
            crate::trace::context(),
            None,
        ))
        .await
    }
    fn handles_automatic_gravity(&self) -> bool {
        self.shared.auto_gravity.load(Ordering::Acquire)
    }
    async fn set_joint_reference(
        &self,
        joints: &[RosTarget],
        motors: [MotorTarget; DOF],
        gravity: Option<[f32; 3]>,
    ) -> Result<()> {
        ensure!(joints.len() == DOF, "expected six joint references");
        self.shared.check_budget(&motors)?;
        ensure!(
            gravity.is_none() || self.handles_automatic_gravity(),
            "automatic gravity envelope is not qualified"
        );
        self.call(Operation::Send(
            self.shared.reference(joints, gravity.is_some()),
            crate::trace::context(),
            gravity,
        ))
        .await
    }
    async fn disable_all(&self) -> Result<()> {
        self.call(Operation::Disable).await
    }
    async fn shutdown(&self) -> Result<()> {
        self.call(Operation::Shutdown).await
    }
    async fn clear_faults(&self) -> Result<()> {
        self.call(Operation::Clear).await
    }
    fn feedback(&self) -> FeedbackSnapshot {
        self.shared.snapshot()
    }
    fn transport_failed(&self) -> bool {
        self.commands.is_closed() || self.shared.failed.load(Ordering::Acquire)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn joint() -> JointProfile {
        let profile: HardwareProfile =
            serde_yaml::from_str(include_str!("../../test/firefly_y6.mock.yaml")).unwrap();
        let mut j = profile.joints[0].clone();
        j.torque_permille = 650;
        j.kp_kd_torque_permille = 500;
        j
    }

    #[test]
    fn missing_factory_record_requires_a_measured_value_for_that_axis() {
        let mut j = joint();
        assert!(Calibration::select_factor(&j, None).is_err());
        j.measured_raw_nm_per_nm_if_factory_missing = Some(1.25);
        assert_eq!(Calibration::select_factor(&j, None).unwrap(), 1.25);
        assert_eq!(Calibration::select_factor(&j, Some(1.05)).unwrap(), 1.05);
        for invalid in [f64::NAN, 0.0, -1.0] {
            j.measured_raw_nm_per_nm_if_factory_missing = Some(invalid);
            assert!(Calibration::select_factor(&j, None).is_err());
        }
    }

    #[test]
    fn shared_drive_ceiling_bounds_pd_with_opposing_feedforward() {
        let j = joint();
        let map = BusConfig::firefly_y6(None).mapping;
        let cal = Calibration {
            factor: 1.0,
            peak_nm: 20.0,
            drive_limit: 400,
        };
        for sign in [-1.0, 1.0] {
            let mut target = MotorTarget {
                torque_nm: sign * 1.9,
                ..Default::default()
            };
            cal.validate_target(&j, map, &target).unwrap();
            target.torque_nm = sign * 2.0;
            assert!(
                cal.validate_target(&j, map, &target).is_err(),
                "must include wire quantization"
            );
        }
        let unrepresentable = Calibration {
            drive_limit: 650,
            ..cal
        };
        assert!(unrepresentable
            .validate_target(&j, map, &MotorTarget::default())
            .is_err());
    }

    #[test]
    fn remaining_pd_budget_and_raw_gain_limits_apply_to_shared_commands() {
        let mut j = joint();
        j.meow_torque_budget.pd_allocation = MeowPdAllocation::Remaining;
        let map = BusConfig::firefly_y6(None).mapping;
        let cal = Calibration {
            factor: 2.0,
            peak_nm: 20.0,
            drive_limit: 300,
        };
        let mut t = MotorTarget {
            torque_nm: 1.0,
            kp_nm_rev: 500.0,
            ..Default::default()
        };
        cal.validate_target(&j, map, &t).unwrap();
        t.kp_nm_rev = 501.0;
        assert!(cal.validate_target(&j, map, &t).is_err());
        t.kp_nm_rev = 100.0;
        t.torque_nm = 3.0;
        assert!(cal.validate_target(&j, map, &t).is_err());
    }
}
