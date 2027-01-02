"""An incoming wall can reach the probe before the controller confirms the turn."""
import math

import numpy as np

from utils.backend import associate_transition_contacts, provisional_side_frames


def local_stop(visit, frame, angle, offset=260.0, sides=('A', 'P', 'L')):
    dx = {'A': 60, 'P': -60, 'L': 0}
    return dict(contacts=[dict(side=s, f=(dx[s], offset + math.tan(math.radians(angle))*dx[s]),
                               side_visit=visit, wall=visit, frame=frame+i)
                          for i, s in enumerate(sides)])


def test_only_late_discriminated_group_changes_to_confirmed_adjacent_wall():
    stops = [local_stop(7, 1, 0), local_stop(7, 10, 0.5), local_stop(7, 21, -20),
             local_stop(7, 31, 0, sides=('L',)), local_stop(8, 41, -19)]
    frames = associate_transition_contacts(stops, np.zeros(len(stops)), [0]*len(stops), {8}, lambda raw: 0 if raw == 8 else raw)
    assert frames == [21, 22, 23]
    assert [s['contacts'][0]['wall'] for s in stops] == [7, 7, 0, 7, 8]


def test_no_wall_change_without_declaration_or_with_parallel_or_distant_face():
    for committed, angle, offset in ((set(), -20, 260), ({2}, 0, 260), ({2}, -20, 430)):
        stops = [local_stop(1, 1, 0), local_stop(1, 10, -20), local_stop(2, 20, angle, offset)]
        assert associate_transition_contacts(stops, np.zeros(3), [0, 0, 0], committed, int) == []


def test_repeated_taps_cannot_imply_an_observable_change_in_direction():
    stops = [local_stop(0, 1, 0), local_stop(0, 9, -5, sides=tuple(['A','P']*25)), local_stop(1, 70, -5)]
    assert associate_transition_contacts(stops, np.zeros(3), [0, 0, 0], {1}, int) == []


def test_side_line_confirmed_by_middle_toe_is_preserved_only_on_commit():
    readings = [dict(ev='probe', frame=i, side=s, contact=True, contact_point=[0.,0.,0.])
                for i,s in enumerate(('A','P','L'),1)]
    events = [dict(ev='turn_start'), *readings, dict(ev='step', step_ev='side_transition_confirmed')]
    assert provisional_side_frames(events+[dict(ev='corner')],6) == set()
    assert provisional_side_frames(events+[dict(ev='turn_abort')],6) == {1,2,3}


def test_drive_between_matching_directions_breaks_the_common_station():
    stops = [local_stop(0, 1, 0), local_stop(0, 10, -20), local_stop(1, 20, -20)]
    assert associate_transition_contacts(stops, np.zeros(3), [0, 10, 30], {1}, int) == []


def test_no_reassignment_without_independent_old_and_new_lines():
    stops = [local_stop(0, 1, -20), local_stop(1, 10, -20)]
    assert associate_transition_contacts(stops, np.zeros(2), [1, 1], {1}, int) == []
    stops.insert(0, local_stop(0, 0, 0))
    stops[-1]['contacts'] = []
    assert associate_transition_contacts(stops, np.zeros(3), [1, 1, 1], {1}, int) == []


def test_ambiguous_mixed_face_stops_cannot_change_wall_or_form_reference():
    stops = [local_stop(0, 1, 0), local_stop(0, 10, -20), local_stop(1, 20, -20)]
    stops[1]['contacts'][2]['f'] = (0, 315.)
    assert associate_transition_contacts(stops, np.zeros(3), [1, 1, 1], {1}, int) == []
    stops[1] = local_stop(0, 10, -20)
    assert associate_transition_contacts(stops, np.zeros(3), [1, None, 1], {1}, int) == []
