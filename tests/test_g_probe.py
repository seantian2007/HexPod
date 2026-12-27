"""The formal G probe must confirm a contact across repeated measurements."""

from x8_follow import Follower


# The house run at 15:48:54 hit these two points with the same 45 mm G reach.
LEFT = dict(contact=True, ext=105.6, contact_point=(270.5, 190.8, -59.5))
AHEAD = dict(contact=True, ext=29.6, contact_point=(255.1, 130.2, -59.5))
MISS = dict(contact=False, ext=120.6, contact_point=None)


class ProbeSequence:
    def __init__(self, replies):
        self.replies = iter(replies)
        self.calls = []

    def probe(self, side, **options):
        assert side == 'G'
        self.calls.append(options)
        return next(self.replies)


def run_probe(*replies, toe_contacts=True):
    follower = Follower.__new__(Follower)
    follower.bot = ProbeSequence(replies)
    follower.toe_contacts = toe_contacts
    events = []
    follower.log = lambda **event: events.append(event)
    result = follower.front_g(fwd=45.0)
    return result, events, follower.bot.calls


def test_cross_segment_conflict():
    result, events, calls = run_probe(LEFT, AHEAD, MISS)
    assert not result['contact'] and not result['left']
    assert [event['ev'] for event in events] == ['probe_conflict', 'front_false']
    assert events[0]['distance'] == 62.5
    assert calls[1]['max_mm'] == calls[2]['max_mm']
    assert 'v_fast' not in calls[1] and 'v_fast' not in calls[2]


def test_extra_probe_can_resolve_conflict():
    left_again = dict(contact=True, ext=104.0, contact_point=(270.5, 189.2, -59.5))
    result, events, calls = run_probe(LEFT, AHEAD, left_again)
    assert result['contact'] and result['left']
    assert (result['bx'], result['by']) == left_again['contact_point'][:2]
    assert len(calls) == 3 and events[0]['ev'] == 'probe_conflict'


def test_consistent_probes_use_two_calls():
    ahead_again = dict(contact=True, ext=30.8, contact_point=(256.3, 130.2, -59.5))
    result, events, calls = run_probe(AHEAD, ahead_again)
    assert result['contact'] and not result['left']
    assert result['contact_point'] == ahead_again['contact_point']
    assert len(calls) == 2 and not events


def test_same_segment_still_requires_close_points():
    farther = dict(contact=True, ext=132.0, contact_point=(270.5, 217.2, -59.5))
    result, events, calls = run_probe(LEFT, farther, MISS)
    assert not result['contact']
    assert events[0]['ev'] == 'probe_conflict' and events[0]['distance'] == 26.4
    assert len(calls) == 3


def test_legacy_probes_keep_existing_confirmation():
    result, events, calls = run_probe(LEFT, AHEAD, toe_contacts=False)
    assert result['contact'] and not result['left']
    assert len(calls) == 2 and not events


if __name__ == '__main__':
    test_cross_segment_conflict()
    test_extra_probe_can_resolve_conflict()
    test_consistent_probes_use_two_calls()
    test_same_segment_still_requires_close_points()
    test_legacy_probes_keep_existing_confirmation()
    print('G probe confirmation: OK')
