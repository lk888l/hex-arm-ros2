//! Build the controller gravity model from the arm URDF plus an optional fixed
//! tool payload recorded in the hardware profile.

use anyhow::{Context, Result};

use crate::profile::HardwareProfile;
#[cfg(test)]
use crate::profile::TipPayloadProfile;

/// Build both the servo and gravity models from the same calibrated Firefly description.
pub fn load_sdk_model(profile: &HardwareProfile) -> Result<hex_arm::ArmModel> {
    use hex_arm::{ArmModel, Description, Point3, Vector3};
    let mut model = ArmModel::new(Description::from_file(
        &profile.urdf_path,
        "base_link",
        "link_6",
    )?)
    .context("load Firefly Y6 SDK model")?;
    anyhow::ensure!(
        model
            .joints()
            .iter()
            .map(|j| j.name.as_str())
            .eq(profile.joints.iter().map(|j| j.name.as_str())),
        "SDK joint order differs from the configured six joints"
    );
    model.set_gravity(Vector3::from(
        profile.gravity_vector_base_m_s2.map(f64::from),
    ))?;
    if let Some(payload) = &profile.tip_payload {
        anyhow::ensure!(
            payload.mount_link == model.flange_name(),
            "payload mount differs from the SDK flange"
        );
        model.set_payload(
            f64::from(payload.mass_kg),
            Point3::from(payload.center_of_mass_xyz_m.map(f64::from)),
        )?;
    }
    Ok(model)
}

pub fn load_profile_dynamics(profile: &HardwareProfile) -> Result<ProfileDynamics> {
    Ok(ProfileDynamics::Sdk(Box::new(load_sdk_model(profile)?)))
}

pub enum ProfileDynamics {
    Sdk(Box<hex_arm::ArmModel>),
    #[cfg(test)]
    Fixture(hex_arm_dynamics::ArmDynamics),
}

impl ProfileDynamics {
    pub fn dof(&self) -> usize {
        match self {
            Self::Sdk(model) => model.dof(),
            #[cfg(test)]
            Self::Fixture(model) => model.dof(),
        }
    }

    pub fn gravity_torque_with(&self, q: &[f32], gravity: [f32; 3]) -> Vec<f32> {
        match self {
            Self::Sdk(model) => {
                let positions = q.iter().map(|v| f64::from(*v)).collect::<Vec<_>>();
                match model
                    .gravity_effort_with(&positions, hex_arm::Vector3::from(gravity.map(f64::from)))
                {
                    Ok(effort) => effort.into_iter().map(|v| v as f32).collect(),
                    // Invalid samples also pass through the runtime's finite-value gate.
                    Err(error) => {
                        tracing::debug!(%error, "SDK gravity sample unavailable");
                        vec![f32::NAN; model.dof()]
                    }
                }
            }
            #[cfg(test)]
            Self::Fixture(model) => model.gravity_torque_with(q, gravity),
        }
    }
}

#[cfg(test)]
impl From<hex_arm_dynamics::ArmDynamics> for ProfileDynamics {
    fn from(dynamics: hex_arm_dynamics::ArmDynamics) -> Self {
        Self::Fixture(dynamics)
    }
}
#[cfg(test)]
mod tests {
    use approx::assert_abs_diff_eq;

    use super::*;
    use crate::profile::IdentityFingerprint;

    fn payload() -> TipPayloadProfile {
        TipPayloadProfile {
            mount_link: "link_6".into(),
            auxiliary_node_id: 15,
            identity: IdentityFingerprint {
                vendor_id: 0x4859_444c,
                product_code: 0xaaaa_0001,
                revision: 9,
                serial_number: 0x2573_510b,
                model: "GR80 trial".into(),
            },
            mass_kg: 1.0,
            center_of_mass_xyz_m: [1.0, 0.0, 0.0],
            source_urdf_sha256: "f74b3e76b14175c788c5ef70dd0c1941958d229a8461da6f20e17543e4ba1114"
                .into(),
            inertial_calibrated: false,
        }
    }

    #[test]
    fn field_arm_trial_payload_changes_the_surveyed_pose_gravity_model() {
        let arm_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../xpkg_urdf_firefly_y6/urdf/xpkg_urdf_firefly_y6.urdf");
        let profile_path =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("test/firefly_y6.mock.yaml");
        let mut profile =
            HardwareProfile::from_path_with_urdf(profile_path, Some(&arm_path)).unwrap();
        let nominal = load_profile_dynamics(&profile).unwrap();
        let mut trial = payload();
        trial.mass_kg = 0.41;
        trial.center_of_mass_xyz_m = [0.005_537_804_7, 0.000_026_829_268, 0.048_889_972];
        profile.tip_payload = Some(trial);
        let augmented = load_profile_dynamics(&profile).unwrap();
        assert_eq!(augmented.dof(), 6);
        let surveyed_q = [0.0, -1.570, 1.570, 0.0, 0.0, 0.0];
        let nominal_gravity =
            nominal.gravity_torque_with(&surveyed_q, profile.gravity_vector_base_m_s2);
        let augmented_gravity =
            augmented.gravity_torque_with(&surveyed_q, profile.gravity_vector_base_m_s2);
        assert!(augmented_gravity.iter().all(|value| value.is_finite()));
        // Regression for the corrected joint-2 sign and conventional -Z
        // gravity candidate.  The previous +1.570 fit reversed J2/J3/J4 and
        // was able to pass the weaker "some axis changed" check below.
        let expected = [0.0, 1.865_3, -5.956_6, -1.157_3, 0.0, 0.0];
        for (actual, expected) in augmented_gravity.iter().zip(expected) {
            assert_abs_diff_eq!(*actual, expected, epsilon = 5.0e-3);
        }
        assert!(nominal_gravity
            .iter()
            .zip(&augmented_gravity)
            .any(|(before, after)| (after - before).abs() > 0.05));
    }
}
