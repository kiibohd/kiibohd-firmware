#[cfg(test)]
mod tests {
    mod factory {
        include!(env!("KIRA_FACTORY_KLL"));
    }
    use factory::*;
    use kll_core::{
        CapabilityEvent, CapabilityRun, StorageOperation, TriggerEvent,
        layout::{LayerLookup, LayerState},
        trigger::Phro,
    };

    type State = LayerState<'static, 256, 32, 16, 8, 64, 64, 16>;

    fn tick(state: &mut State, events: &[(u16, Phro)]) -> Vec<CapabilityRun> {
        for &(index, input) in events {
            state
                .process_trigger::<64>(TriggerEvent::Switch {
                    index,
                    state: input,
                    last_state: 0,
                })
                .unwrap();
        }
        let mut actions = Vec::new();
        loop {
            let batch = state.finalize_triggers::<64>();
            let mut more = false;
            for &action in &batch {
                if let CapabilityRun::LayerState {
                    layer,
                    layer_state,
                    state: event,
                } = action
                {
                    let change =
                        state.set_layer_flag(layer, layer_state, event == CapabilityEvent::Initial);
                    if change != TriggerEvent::None {
                        state.process_trigger::<64>(change).unwrap();
                        more = true;
                    }
                }
            }
            actions.extend(batch);
            if !more {
                break;
            }
        }
        state.increment_time();
        actions
    }

    #[test]
    fn factory_control_chord_and_held_key_release() {
        for (first, second) in [(94, 83), (83, 94), (0, 0)] {
            let mut state = State::new(
                LayerLookup::new(
                    LAYER_LOOKUP,
                    TRIGGER_GUIDES,
                    RESULT_GUIDES,
                    TRIGGER_RESULT_MAPPING,
                    &[0],
                ),
                0,
            );
            let activation = if first != 0 {
                tick(&mut state, &[(first, Phro::Press)]);
                tick(&mut state, &[(first, Phro::Hold), (second, Phro::Press)])
            } else {
                tick(&mut state, &[(83, Phro::Press), (94, Phro::Press)])
            };
            assert!(
                activation.iter().any(|action| matches!(
                    action,
                    CapabilityRun::LayerState {
                        layer: 1,
                        state: CapabilityEvent::Initial,
                        ..
                    }
                )),
                "{activation:?}"
            );
            let suppression = activation;
            assert_eq!(
                suppression
                    .iter()
                    .filter(|action| matches!(
                        action,
                        CapabilityRun::HidKeyboardState {
                            state: CapabilityEvent::Initial,
                            ..
                        }
                    ))
                    .count(),
                2
            );
            let home = tick(&mut state, &[(16, Phro::Press)]);
            assert!(home.iter().any(|action| matches!(
                action,
                CapabilityRun::HidConsumerControl {
                    state: CapabilityEvent::Initial,
                    ..
                }
            )));
            let save = tick(&mut state, &[(13, Phro::Press)]);
            assert!(save.iter().any(|action| matches!(
                action,
                CapabilityRun::StorageControl {
                    operation: StorageOperation::Save,
                    state: CapabilityEvent::Initial
                }
            )));
            tick(&mut state, &[(83, Phro::Release), (94, Phro::Release)]);
            let release = tick(&mut state, &[(16, Phro::Release)]);
            assert!(release.iter().any(|action| matches!(
                action,
                CapabilityRun::HidConsumerControl {
                    state: CapabilityEvent::Last,
                    ..
                }
            )));
            let base = tick(&mut state, &[(16, Phro::Press)]);
            assert!(base.iter().any(|action| matches!(
                action,
                CapabilityRun::HidKeyboard {
                    state: CapabilityEvent::Initial,
                    ..
                }
            )));
            assert!(
                !base
                    .iter()
                    .any(|action| matches!(action, CapabilityRun::HidConsumerControl { .. }))
            );
        }
    }

    #[test]
    fn factory_lighting_chord_resolves_and_releases() {
        use kll_core::pixel::{AnimationControl, LedControl};
        let mut state = State::new(
            LayerLookup::new(
                LAYER_LOOKUP,
                TRIGGER_GUIDES,
                RESULT_GUIDES,
                TRIGGER_RESULT_MAPPING,
                &[0],
            ),
            0,
        );
        let activation = tick(&mut state, &[(94, Phro::Press), (93, Phro::Press)]);
        assert!(activation.iter().any(|action| matches!(
            action,
            CapabilityRun::LayerState {
                layer: 2,
                state: CapabilityEvent::Initial,
                ..
            }
        )));
        let reset = tick(&mut state, &[(1, Phro::Press)]);
        assert!(reset.iter().any(|action| matches!(
            action,
            CapabilityRun::PixelAnimationControl {
                mode: AnimationControl::Reset,
                state: CapabilityEvent::Initial
            }
        )));
        assert!(reset.iter().any(|action| matches!(
            action,
            CapabilityRun::PixelLedControl {
                mode: LedControl::FpsDefault,
                amount: 0,
                state: CapabilityEvent::Initial
            }
        )));
        tick(
            &mut state,
            &[(1, Phro::Release), (93, Phro::Release), (94, Phro::Release)],
        );
        let default = tick(&mut state, &[(1, Phro::Press)]);
        assert!(
            default
                .iter()
                .any(|action| matches!(action, CapabilityRun::HidKeyboard { .. }))
        );
        assert!(
            !default
                .iter()
                .any(|action| matches!(action, CapabilityRun::PixelAnimationControl { .. }))
        );
    }
}
