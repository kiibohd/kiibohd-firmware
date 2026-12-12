use super::*;

#[test]
fn every_populated_cell_round_trips_to_its_physical_position() {
    assert_eq!(SWITCH_REMAP.len(), 19 * 6);
    for (physical, &code) in SWITCH_REMAP.iter().enumerate() {
        if code != 0 {
            assert_eq!(matrix_position(usize::from(code)), Some(physical));
        }
    }
    assert_eq!(matrix_position(0), None);
    assert_eq!(matrix_position(256), None);
}
