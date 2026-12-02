"""Manual display-dependent smoke test for the desktop runner."""
from pathlib import Path
import sys
import time
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'app' / 'gui'))
from main import App


def pump(app, until, timeout=10):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        app.update()
        if until():
            return
        time.sleep(0.01)
    raise AssertionError('GUI action timed out')


def field(app, name, value):
    app.fields[name].delete(0, 'end')
    app.fields[name].insert(0, str(value))


def main():
    app = App()
    try:
        app.update()
        app.placement.set('A · Старт')
        x, y = app._coords(-60, -20)
        app._map_click(SimpleNamespace(x=x, y=y))
        app.placement.set('Б · Ціль')
        x, y = app._coords(60, 20)
        app._map_click(SimpleNamespace(x=x, y=y))
        assert app._point('start') == (-60, -20)
        assert app._point('goal') == (60, 20)
        app.playback.set('5×')
        app._start()
        assert app.sim and app.running
        assert app.fields['speed'].cget('state') == 'disabled'
        field(app, 'wind_north', '-1')
        app._apply_wind()
        app._gust()
        assert not app.error_text.get()
        pump(app, lambda: app.last_state.steps >= 20)
        app._start()  # pause
        paused_steps = app.last_state.steps
        end = time.monotonic() + 0.15
        while time.monotonic() < end:
            app.update()
            time.sleep(0.01)
        assert app.last_state.steps == paused_steps
        app._start()  # resume
        pump(app, lambda: not app.running)
        assert app.last_state.status == 3, app.error_text.get()
        assert app.last_state.outputs > 0
        app._reset()
        assert app.sim is None and app.fields['speed'].cget('state') == 'normal'
        field(app, 'goal_east', -60)
        field(app, 'goal_north', -20)
        app._start()
        assert app.sim is None and app.error_text.get()
        print('GUI smoke: points, wind, gust, pause, resume, arrival, reset and validation PASS')
    finally:
        app._close()


if __name__ == '__main__':
    main()
