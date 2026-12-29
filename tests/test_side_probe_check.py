import csv
import io
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

import side_probe_check as check
from utils.contact_geometry import TOE_L2


def stationary_bot(results):
    frame = dict(frame=10, i_mA=800., v_bus=7., imu_yaw=0.)
    raw = iter(results)
    bot = SimpleNamespace(link=SimpleNamespace(frame=frame), _frame=lambda: frame)
    def once(side, *_):
        gap = next(raw)
        frame['frame'] += 1
        if gap is None:
            return f'probe side={side} contact=0 ext=52 x=nan y=nan z=nan base=800 peak=840 by=max_reach'
        return (f'probe side={side} contact=1 ext={gap} x=0 y={TOE_L2[1]+gap} z=-39 '
                'base=800 peak=980 by=current')
    bot._probe_once = Mock(side_effect=once)
    return bot


def test_cli_records_matched_strokes_and_closes_robot(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    bot = stationary_bot([30, 34, 32] * 2)
    bot.ready, bot.close = Mock(), Mock()
    link, factory = Mock(), Mock(return_value=bot)
    monkeypatch.setattr(check, 'UdpLink', Mock(return_value=link))
    monkeypatch.setattr(check, 'Robot', factory)
    assert check.main(['--host', 'localhost']) == 0
    factory.assert_called_once_with(link, record=False, gait='ripple')
    assert [c.args for c in bot._probe_once.call_args_list] == [
        (s, 150, 52, 50, 20, 0, None) for s in 'APLAPL']
    table = next(tmp_path.glob('logs/side_probe_check_*/probes.csv'))
    with table.open() as fh:
        rows = list(csv.DictReader(fh))
    assert [(r['side'], r['frame_start'], r['frame_end']) for r in rows] == [
        (s, str(10+i), str(11+i)) for i, s in enumerate('APLAPL')]
    assert rows[-1]['center_residual_mm'] == '0.0' and rows[-1]['status'] == 'ok'
    bot.close.assert_called_once_with()
    link.start_recording.assert_called_once_with(str(table.parent.relative_to(tmp_path)))


@pytest.mark.parametrize('readings,last', [
    ([30, None], 'max_reach'), ([30, 30, 41], 'disagrees'), ([30, 34, 32, 46], 'changed')])
def test_miss_or_inconsistency_stops_before_next_request(readings, last):
    bot = stationary_bot(readings)
    stream = io.StringIO()
    assert not check.collect(bot, stream)
    rows = list(csv.DictReader(io.StringIO(stream.getvalue())))
    assert len(rows) == bot._probe_once.call_count == len(readings)
    assert last in rows[-1]['status']


def test_low_standing_voltage_stops_before_first_probe():
    bot = stationary_bot([])
    bot.link.frame['v_bus'] = 5.93
    stream = io.StringIO()
    assert not check.collect(bot, stream)
    bot._probe_once.assert_not_called()
    assert '5.93 V' in next(csv.DictReader(io.StringIO(stream.getvalue())))['status']
