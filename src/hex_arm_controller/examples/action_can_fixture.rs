//! Test peer for scripts/test-action-can.py. Its only CAN transport is in memory.
mod fixture_bus;

use anyhow::{Context, Result};
use clap::Parser;
use fixture_bus::MemoryArm;
use hex_arm_controller::{
    motor::MeowBackend, payload_dynamics::load_profile_dynamics, profile::HardwareProfile,
    protocol, runtime::ArmRuntime,
};
use std::{fs, path::PathBuf, sync::Arc};

#[derive(Parser)]
struct Arguments {
    #[arg(long)]
    profile: PathBuf,
    #[arg(long)]
    urdf: PathBuf,
    #[arg(long)]
    listen: String,
    #[arg(long)]
    trace: PathBuf,
}

#[tokio::main(flavor = "multi_thread", worker_threads = 4)]
async fn main() -> Result<()> {
    tracing_subscriber::fmt().with_env_filter("info").init();
    let args = Arguments::parse();
    let profile = Arc::new(HardwareProfile::from_path_with_urdf(
        args.profile,
        Some(&args.urdf),
    )?);
    let retained_limits = profile
        .gui_gr80
        .as_ref()
        .and(profile.bus.shared_mit_drive_limit_permille);
    let arm = MemoryArm::new(profile.bus.heartbeat_node_id, retained_limits);
    let backend = Arc::new(MeowBackend::with_bus(profile.clone(), arm.clone())?);
    let runtime = Arc::new(ArmRuntime::new(
        profile.clone(),
        backend,
        load_profile_dynamics(&profile)?,
    ));
    let feedback = tokio::spawn(arm.clone().publish_feedback());
    runtime.initialize().await?;
    let mut config = zenoh::Config::default();
    for (key, value) in [
        ("mode", "\"peer\"".into()),
        ("listen/endpoints", serde_json::to_string(&[args.listen])?),
        ("scouting/multicast/enabled", "false".into()),
    ] {
        config
            .insert_json5(key, &value)
            .map_err(anyhow::Error::msg)?;
    }
    let session = zenoh::open(config).await.map_err(anyhow::Error::msg)?;
    let mut api = protocol::serve(session, runtime.clone(), fs::read_to_string(args.urdf)?).await?;
    let task = tokio::spawn(runtime.clone().run_control_loop());
    println!("Memory CAN driver ready");
    let outcome = tokio::select! {
        signal = tokio::signal::ctrl_c() => signal.context("wait for test shutdown"),
        err = api.wait_for_failure() => Err(err),
    };
    runtime.begin_shutdown();
    task.await?;
    let shutdown = runtime.shutdown().await;
    let closed = api.cancel_and_join().await;
    feedback.abort();
    arm.write_trace(&args.trace)?;
    shutdown.and(closed).and(outcome)
}
