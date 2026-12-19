//! The signal model: fixed-time plans, each running its phases in turn (see
//! `docs/models/signals.md`). Replaced by editing this module,
//! for actuated control say.

use arrayvec::ArrayVec;

use slotmap::SecondaryMap;

use crate::network::{MovementId, SignalId, SignalPlan, SimNetwork};

/// What a movement's signal shows. In its serde form, `"red"`, `"amber"` or
/// `"green"`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "lowercase"))]
pub enum Light {
    /// Stop, unless it can't safely.
    #[default]
    Red,
    /// Stop if it can, the light about to turn red.
    Amber,
    /// Go.
    Green,
}

/// A movement's light, and for how many steps it has shown it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MovementLight {
    /// The light it shows.
    pub light: Light,
    /// How many steps it has shown it for, from 0 as it changes.
    pub steps: u32,
}

/// A controller's place in its plan.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct SignalState {
    /// The phase it is in.
    pub phase: u16,
    /// Steps since the phase began.
    pub steps: u32,
}

/// A controller as it runs: its place in its plan, its movements' lights, and
/// those set from outside.
#[derive(Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Signal {
    pub(crate) state: SignalState,
    /// Each movement's light, by its index in the plan.
    pub(crate) lights: Vec<MovementLight>,
    /// Each movement's light as set from outside, held there until released,
    /// if it is (see [`Simulation::set_light`](crate::Simulation::set_light)).
    pub(crate) set: Vec<Option<Light>>,
}

impl Signal {
    /// A controller of `plan` at the start, in its first phase, with every
    /// light red and just turned so: it starts with its clearance.
    fn new(plan: &SignalPlan) -> Self {
        let n = plan.movements.len();
        Signal {
            state: SignalState::default(),
            lights: vec![MovementLight::default(); n],
            set: vec![None; n],
        }
    }
}

/// Every controller as it runs, by its plan's id.
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub(crate) struct Signals(SecondaryMap<SignalId, Signal>);

impl Signals {
    /// A movement's light now. Panics if its plan isn't the network's.
    pub(crate) fn light(&self, movement: MovementId) -> MovementLight {
        self.0[movement.signal].lights[movement.index as usize]
    }

    /// A movement's light as set from outside, if it is.
    pub(crate) fn set_light_of(&self, movement: MovementId) -> Option<Light> {
        self.0[movement.signal].set[movement.index as usize]
    }

    /// Sets a movement's light from outside, or releases it with `None`.
    pub(crate) fn set_light(&mut self, movement: MovementId, light: Option<Light>) {
        self.0[movement.signal].set[movement.index as usize] = light;
    }

    /// Brings the controllers in line with `network`'s plans: a plan with no
    /// controller, or one whose movements no longer match it, starts afresh,
    /// and a controller whose plan is gone goes. The rest carry on.
    pub(crate) fn sync(&mut self, network: &SimNetwork) {
        self.0.retain(|id, _| network.contains_signal(id));
        for (id, plan) in network.signals() {
            let n = plan.movements.len();
            let fits = self.0.get(id).is_some_and(|s| s.lights.len() == n && s.set.len() == n);
            if !fits {
                self.0.insert(id, Signal::new(plan));
            }
        }
    }

    /// Advances every controller by one step of `dt` seconds. Each one's lights
    /// change all at once, from their states before the step; one set from
    /// outside is that light.
    pub(crate) fn step(&mut self, network: &SimNetwork, dt: f64) {
        for (id, plan) in network.signals() {
            let Signal { state, lights, set } = &mut self.0[id];
            step_one(plan, state, lights, set, dt);
        }
    }
}

fn step_one(
    plan: &SignalPlan,
    state: &mut SignalState,
    lights: &mut [MovementLight],
    set: &[Option<Light>],
    dt: f64,
) {
    if plan.phases.is_empty() {
        return;
    }
    let lasted = |steps: u32, seconds: f64| f64::from(steps) * dt >= seconds;
    // On to the next phase once this one has lasted its duration, counted from
    // when all its movements are green.
    let phase = plan.phases[state.phase as usize];
    let in_phase = |i: usize| phase.green & (1 << i) != 0;
    let mut green = (0..lights.len()).filter(|&i| in_phase(i)).map(|i| lights[i]);
    // While one of its movements is set, from when it began, as one held red
    // would otherwise hold the phase for ever.
    let any_set = (0..lights.len()).any(|i| in_phase(i) && set[i].is_some());
    let done = match green.clone().next() {
        Some(_) if !any_set => {
            green.all(|l| l.light == Light::Green && lasted(l.steps, phase.duration))
        }
        _ => lasted(state.steps, phase.duration),
    };
    if done {
        state.phase = ((state.phase as usize + 1) % plan.phases.len()) as u16;
        state.steps = 0;
    } else {
        state.steps = state.steps.saturating_add(1);
    }
    let phase = plan.phases[state.phase as usize];

    // Every movement's next light, from the lights as they are.
    let next: ArrayVec<Light, 64> = (0..lights.len())
        .map(|i| {
            if let Some(light) = set[i] {
                return light;
            }
            let (now, movement) = (lights[i], &plan.movements[i]);
            let wanted = phase.green & (1 << i) != 0;
            // Every movement it conflicts with red, for long enough to clear.
            let clear = || {
                (0..lights.len()).filter(|&j| movement.conflicts & (1 << j) != 0).all(|j| {
                    lights[j].light == Light::Red
                        && lasted(lights[j].steps, plan.movements[j].clearance)
                })
            };
            match (now.light, wanted) {
                (Light::Green, false) => Light::Amber,
                (Light::Amber, false) if lasted(now.steps, movement.amber) => Light::Red,
                (Light::Amber, true) => Light::Green,
                (Light::Red, true) if clear() => Light::Green,
                (light, _) => light,
            }
        })
        .collect();
    for (light, next) in lights.iter_mut().zip(next) {
        match light.light == next {
            true => light.steps = light.steps.saturating_add(1),
            false => *light = MovementLight { light: next, steps: 0 },
        }
    }
}

#[cfg(test)]
mod test {
    use super::*;
    use crate::network::{Movement, Phase};

    const DT: f64 = 0.1;

    /// Two movements in conflict, each green in its own 10 s phase, with 3 s
    /// of amber and 2 s of clearance.
    fn plan() -> SignalPlan {
        let movement = |conflicts| Movement { conflicts, amber: 3.0, clearance: 2.0 };
        SignalPlan {
            movements: vec![movement(0b10), movement(0b01)],
            phases: vec![
                Phase { green: 0b01, duration: 10.0 },
                Phase { green: 0b10, duration: 10.0 },
            ],
        }
    }

    /// The lights at each step for `seconds`.
    fn run(seconds: f64) -> Vec<[Light; 2]> {
        run_set(seconds, |_| [None; 2])
    }

    /// The lights at each step for `seconds`, set from outside as `set` has
    /// them at each time.
    fn run_set(seconds: f64, set: impl Fn(f64) -> [Option<Light>; 2]) -> Vec<[Light; 2]> {
        run_plan(&plan(), seconds, set)
    }

    /// The lights at each step of `plan` for `seconds`, set from outside as
    /// `set` has them at each time.
    fn run_plan(
        plan: &SignalPlan,
        seconds: f64,
        set: impl Fn(f64) -> [Option<Light>; 2],
    ) -> Vec<[Light; 2]> {
        let mut state = SignalState::default();
        let mut lights = [MovementLight::default(); 2];
        (0..(seconds / DT).round() as usize)
            .map(|i| {
                step_one(plan, &mut state, &mut lights, &set(i as f64 * DT), DT);
                [lights[0].light, lights[1].light]
            })
            .collect()
    }

    #[test]
    fn a_light_set_holds_and_its_plan_takes_it_on_again_once_released() {
        use Light::*;
        // The first movement held red for a minute, then released.
        let lights = run_set(120.0, |t| [(t < 60.0).then_some(Red), None]);
        let held = (60.0 / DT) as usize;
        assert!(lights[..held].iter().all(|l| l[0] == Red));
        // Its phase still passes, on its time, so the other has its green.
        assert!(lights[..held].iter().any(|l| l[1] == Green));
        // Released, it is green again before long.
        assert!(lights[held..].iter().any(|l| l[0] == Green));
        // And a light set green is green at once, whatever the plan wants.
        let lights = run_set(20.0, |_| [None, Some(Green)]);
        assert_eq!(lights[0][1], Green);
        assert!(lights.iter().all(|l| l[1] == Green));
    }

    /// The step at which `pattern` first appears, in seconds.
    fn first(lights: &[[Light; 2]], pattern: [Light; 2]) -> f64 {
        lights.iter().position(|&l| l == pattern).unwrap() as f64 * DT
    }

    #[test]
    fn conflicting_movements_are_never_green_together() {
        let lights = run(120.0);
        assert!(!lights.contains(&[Light::Green, Light::Green]));
        assert!(!lights.iter().any(|&l| l.contains(&Light::Amber) && l.contains(&Light::Green)));
    }

    #[test]
    fn green_comes_after_the_others_clearance_and_lasts_its_phase() {
        use Light::*;
        let lights = run(60.0);
        // All red at first, for the other movement's clearance.
        let g0 = first(&lights, [Green, Red]);
        assert!((g0 - 2.0).abs() < 0.15, "first green at {g0}");
        // Green for its phase, then amber for its amber time, then red.
        let a0 = first(&lights, [Amber, Red]);
        assert!((a0 - g0 - 10.0).abs() < 0.15, "amber at {a0}");
        let g1 = first(&lights, [Red, Green]);
        // Red after 3 s of amber, then the other's green after 2 s of clearance.
        assert!((g1 - a0 - 5.0).abs() < 0.25, "second green at {g1}");
    }

    #[test]
    fn a_phase_with_nothing_green_is_all_red_for_its_duration_from_when_it_begins() {
        use Light::*;
        // The first movement's phase, then 15 s with nothing green, as for
        // pedestrians crossing, then the second's.
        let mut plan = plan();
        plan.phases.insert(1, Phase { green: 0, duration: 15.0 });
        let lights = run_plan(&plan, 60.0, |_| [None; 2]);
        let a0 = first(&lights, [Amber, Red]);
        let g1 = first(&lights, [Red, Green]);
        // Amber, then red, all within the 15 s, then the other's green once
        // it is over, as its clearance has long passed.
        assert!(lights.iter().all(|&l| l != [Green, Green]));
        assert!(
            (g1 - a0 - 15.0).abs() < 0.25,
            "second green {g1}, {a0} after amber"
        );
    }
}
