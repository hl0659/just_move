//! The body-only skeleton this crate solves onto.
//!
//! Bone names follow the VRM humanoid list. Convention used throughout this
//! crate ("internal space"): right-handed, +Y up, the T-pose character faces
//! +Z, the character's left is +X, and **every bone's rest frame is the
//! identity in world space** (the "normalized humanoid" convention). A bone's
//! global rotation is therefore "how far this body part is rotated from the
//! T-pose", and local = parent_global⁻¹ · global.

use glam::{DQuat, DVec3};

pub const BONE_COUNT: usize = 17;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(usize)]
pub enum Bone {
    Hips = 0,
    Spine,
    Chest,
    Neck,
    Head,
    LeftUpperArm,
    LeftLowerArm,
    LeftHand,
    RightUpperArm,
    RightLowerArm,
    RightHand,
    LeftUpperLeg,
    LeftLowerLeg,
    LeftFoot,
    RightUpperLeg,
    RightLowerLeg,
    RightFoot,
}

use Bone::*;

/// Parents always precede children in this order.
pub const BONES: [Bone; BONE_COUNT] = [
    Hips, Spine, Chest, Neck, Head, LeftUpperArm, LeftLowerArm, LeftHand, RightUpperArm,
    RightLowerArm, RightHand, LeftUpperLeg, LeftLowerLeg, LeftFoot, RightUpperLeg, RightLowerLeg,
    RightFoot,
];

impl Bone {
    pub fn idx(self) -> usize {
        self as usize
    }

    pub fn name(self) -> &'static str {
        match self {
            Hips => "hips",
            Spine => "spine",
            Chest => "chest",
            Neck => "neck",
            Head => "head",
            LeftUpperArm => "leftUpperArm",
            LeftLowerArm => "leftLowerArm",
            LeftHand => "leftHand",
            RightUpperArm => "rightUpperArm",
            RightLowerArm => "rightLowerArm",
            RightHand => "rightHand",
            LeftUpperLeg => "leftUpperLeg",
            LeftLowerLeg => "leftLowerLeg",
            LeftFoot => "leftFoot",
            RightUpperLeg => "rightUpperLeg",
            RightLowerLeg => "rightLowerLeg",
            RightFoot => "rightFoot",
        }
    }

    /// Parent among the bones this crate solves. The VRM shoulder (clavicle)
    /// bones sit between chest and upper arm but are not solved here (they
    /// stay at rest), so the upper arms hang directly off the chest.
    pub fn parent(self) -> Option<Bone> {
        Some(match self {
            Hips => return None,
            Spine => Hips,
            Chest => Spine,
            Neck => Chest,
            Head => Neck,
            LeftUpperArm | RightUpperArm => Chest,
            LeftLowerArm => LeftUpperArm,
            LeftHand => LeftLowerArm,
            RightLowerArm => RightUpperArm,
            RightHand => RightLowerArm,
            LeftUpperLeg | RightUpperLeg => Hips,
            LeftLowerLeg => LeftUpperLeg,
            LeftFoot => LeftLowerLeg,
            RightLowerLeg => RightUpperLeg,
            RightFoot => RightLowerLeg,
        })
    }
}

/// Proportions of the performer, measured from the video (medians over the
/// clip), expressed as T-pose rest offsets. Used for forward kinematics
/// during cleanup, and exported with the clip so a retargeter knows the
/// source proportions.
#[derive(Clone, Debug)]
pub struct Skeleton {
    /// Head position of each bone relative to its parent's head, in the rest
    /// pose (metres). Hips is zero.
    pub offset: [DVec3; BONE_COUNT],
    /// Two floor-contact points per effector (see `EFFECTORS`), in the end
    /// bone's frame relative to its head. Feet: heel, toe tip. Hands: heel of
    /// the palm, knuckles.
    pub contact_points: [[DVec3; 2]; 4],
}

impl Skeleton {
    /// Build from measured lengths (all metres).
    #[allow(clippy::too_many_arguments)]
    pub fn from_measurements(
        torso: f64,
        shoulder_width: f64,
        hip_width: f64,
        upper_arm: f64,
        lower_arm: f64,
        thigh: f64,
        shin: f64,
        neck_to_head: f64,
        heel: DVec3,
        foot_len: f64,
        hand_len: f64,
    ) -> Self {
        let mut offset = [DVec3::ZERO; BONE_COUNT];
        offset[Spine.idx()] = DVec3::new(0.0, 0.15 * torso, 0.0);
        offset[Chest.idx()] = DVec3::new(0.0, 0.35 * torso, 0.0);
        offset[Neck.idx()] = DVec3::new(0.0, 0.5 * torso, 0.0);
        offset[Head.idx()] = DVec3::new(0.0, neck_to_head, 0.0);
        offset[LeftUpperArm.idx()] = DVec3::new(0.5 * shoulder_width, 0.5 * torso, 0.0);
        offset[RightUpperArm.idx()] = DVec3::new(-0.5 * shoulder_width, 0.5 * torso, 0.0);
        offset[LeftLowerArm.idx()] = DVec3::new(upper_arm, 0.0, 0.0);
        offset[RightLowerArm.idx()] = DVec3::new(-upper_arm, 0.0, 0.0);
        offset[LeftHand.idx()] = DVec3::new(lower_arm, 0.0, 0.0);
        offset[RightHand.idx()] = DVec3::new(-lower_arm, 0.0, 0.0);
        offset[LeftUpperLeg.idx()] = DVec3::new(0.5 * hip_width, 0.0, 0.0);
        offset[RightUpperLeg.idx()] = DVec3::new(-0.5 * hip_width, 0.0, 0.0);
        offset[LeftLowerLeg.idx()] = DVec3::new(0.0, -thigh, 0.0);
        offset[RightLowerLeg.idx()] = DVec3::new(0.0, -thigh, 0.0);
        offset[LeftFoot.idx()] = DVec3::new(0.0, -shin, 0.0);
        offset[RightFoot.idx()] = DVec3::new(0.0, -shin, 0.0);
        let toe = heel + DVec3::new(0.0, 0.0, foot_len);
        // Rest pose has palms down, so the palm side of the hand is -Y.
        let palm = DVec3::new(0.0, -0.03, 0.0);
        let contact_points = [
            [heel, toe],
            [heel, toe],
            [palm, DVec3::new(hand_len, -0.015, 0.0)],
            [palm, DVec3::new(-hand_len, -0.015, 0.0)],
        ];
        Skeleton { offset, contact_points }
    }

    /// A plausible adult, used by tests and as a fallback.
    pub fn default_adult() -> Self {
        Self::from_measurements(
            0.50,
            0.36,
            0.20,
            0.29,
            0.26,
            0.42,
            0.41,
            0.12,
            DVec3::new(0.0, -0.07, -0.05),
            0.20,
            0.09,
        )
    }

    pub fn thigh(&self) -> f64 {
        self.offset[LeftLowerLeg.idx()].length()
    }
    pub fn shin(&self) -> f64 {
        self.offset[LeftFoot.idx()].length()
    }
    /// (upper, lower) segment lengths of an effector's limb.
    pub fn limb_lengths(&self, effector: usize) -> (f64, f64) {
        let (_, lower, end) = EFFECTORS[effector].chain;
        (self.offset[lower.idx()].length(), self.offset[end.idx()].length())
    }
    /// Height of the hips above the floor when standing straight.
    pub fn standing_hips_height(&self) -> f64 {
        self.rest_hips_height()
    }
    /// Height of the hips above the lowest foot contact point in the T-pose.
    pub fn rest_hips_height(&self) -> f64 {
        let pos = self.fk(DVec3::ZERO, &[DQuat::IDENTITY; BONE_COUNT]);
        let mut low = f64::INFINITY;
        for e in [FOOT_L, FOOT_R] {
            for p in self.effector_points(e, pos[EFFECTORS[e].chain.2.idx()], DQuat::IDENTITY) {
                low = low.min(p.y);
            }
        }
        -low
    }

    /// Bone head positions from global rotations and the hips position.
    pub fn fk(&self, root: DVec3, global: &[DQuat; BONE_COUNT]) -> [DVec3; BONE_COUNT] {
        let mut pos = [DVec3::ZERO; BONE_COUNT];
        for b in BONES {
            pos[b.idx()] = match b.parent() {
                None => root,
                Some(p) => pos[p.idx()] + global[p.idx()] * self.offset[b.idx()],
            };
        }
        pos
    }

    /// World positions of an effector's two contact points.
    pub fn effector_points(&self, effector: usize, end_pos: DVec3, end_rot: DQuat) -> [DVec3; 2] {
        let [a, b] = self.contact_points[effector];
        [end_pos + end_rot * a, end_pos + end_rot * b]
    }
}

pub fn to_local(global: &[DQuat; BONE_COUNT]) -> [DQuat; BONE_COUNT] {
    let mut local = [DQuat::IDENTITY; BONE_COUNT];
    for b in BONES {
        local[b.idx()] = match b.parent() {
            None => global[b.idx()],
            Some(p) => (global[p.idx()].inverse() * global[b.idx()]).normalize(),
        };
    }
    local
}

pub fn to_global(local: &[DQuat; BONE_COUNT]) -> [DQuat; BONE_COUNT] {
    let mut global = [DQuat::IDENTITY; BONE_COUNT];
    for b in BONES {
        global[b.idx()] = match b.parent() {
            None => local[b.idx()],
            Some(p) => (global[p.idx()] * local[b.idx()]).normalize(),
        };
    }
    global
}

/// A limb end that can be planted on the floor.
pub struct Effector {
    /// Canonical (CONTRACT.md) name of the end bone.
    pub name: &'static str,
    /// (upper, lower, end) bones of the limb.
    pub chain: (Bone, Bone, Bone),
}

pub const FOOT_L: usize = 0;
pub const FOOT_R: usize = 1;
pub const HAND_L: usize = 2;
pub const HAND_R: usize = 3;

pub const EFFECTORS: [Effector; 4] = [
    Effector { name: "foot.L", chain: (LeftUpperLeg, LeftLowerLeg, LeftFoot) },
    Effector { name: "foot.R", chain: (RightUpperLeg, RightLowerLeg, RightFoot) },
    Effector { name: "hand.L", chain: (LeftUpperArm, LeftLowerArm, LeftHand) },
    Effector { name: "hand.R", chain: (RightUpperArm, RightLowerArm, RightHand) },
];
