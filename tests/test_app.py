"""Exercise UI input and drawing with SDL's in-memory display driver."""

import os
from pathlib import Path

# Set SDL drivers before importing Pygame so these tests never open a real window.
os.environ["SDL_VIDEODRIVER"] = "dummy"
os.environ["SDL_AUDIODRIVER"] = "dummy"

import pygame
import pytest

from octopus_controller.app import SIMULATION_STEP, Application
from octopus_controller.view import WINDOW_SIZE, WORLD, draw_scene


def press(application: Application, key: int) -> bool:
    """Send one key-down event and return the application's continuation flag.

    :param application: Experiment receiving the event.
    :param key: Pygame keyboard constant.
    :return: Whether the application should remain running.
    """
    return application.handle_event(pygame.event.Event(pygame.KEYDOWN, key=key))


def test_pause_step_resume_and_reset(make_reaching_application) -> None:
    """Pause freezes motion, stepping advances once and reset restores the pose."""
    application = make_reaching_application()
    original = application.controller.arm.points
    press(application, pygame.K_SPACE)
    application.advance(0.1)
    assert application.controller.arm.points == original
    press(application, pygame.K_n)
    assert application.controller.arm.points != original
    press(application, pygame.K_r)
    assert application.controller.arm.points == original
    press(application, pygame.K_SPACE)
    application.advance(SIMULATION_STEP)
    assert application.controller.arm.points != original
    assert not press(application, pygame.K_ESCAPE)


def test_drag_target_and_release() -> None:
    """Dragging clamps to the world and release stops further target movement."""
    application = Application()
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=(500, 200))
    )
    assert application.controller.target == pytest.approx(
        application.camera.unproject((500, 200))
    )
    application.handle_event(pygame.event.Event(pygame.MOUSEMOTION, pos=(-100, 900)))
    assert application.controller.target == pytest.approx(
        application.camera.unproject((WORLD.left, WORLD.bottom - 1))
    )
    application.handle_event(pygame.event.Event(pygame.MOUSEBUTTONUP, button=1))
    application.handle_event(pygame.event.Event(pygame.MOUSEMOTION, pos=(100, 100)))
    assert application.controller.target == pytest.approx(
        application.camera.unproject((WORLD.left, WORLD.bottom - 1))
    )


def test_parameter_changes_and_defaults(make_reaching_application) -> None:
    """Geometry resets preserve the target; speed changes preserve the pose."""
    application = make_reaching_application()
    application.controller.set_target((420, 200))
    press(application, pygame.K_RIGHTBRACKET)
    assert application.controller.arm.parameters.segment_count == 21
    assert application.controller.target == (420, 200)
    application.advance(0.1)
    before = application.controller.arm.points
    press(application, pygame.K_QUOTE)
    assert application.controller.arm.parameters.turning_speed == 1.75
    assert application.controller.arm.points == before
    for _ in range(100):
        press(application, pygame.K_LEFTBRACKET)
        press(application, pygame.K_COMMA)
    assert application.controller.arm.parameters.segment_count == 2
    assert application.controller.arm.parameters.maximum_bend > 0
    press(application, pygame.K_d)
    assert application.controller.arm.parameters.segment_count == 20


def test_fixed_steps_do_not_depend_on_render_frequency(
    make_reaching_application,
) -> None:
    """Different frame groupings produce the same one-second simulation."""
    slow, fast = make_reaching_application(), make_reaching_application()
    for _ in range(30):
        slow.advance(1 / 30)
    for _ in range(120):
        fast.advance(1 / 120)
    assert slow.controller.arm.angles == pytest.approx(fast.controller.arm.angles)


def test_renderer_and_packaged_icon() -> None:
    """Render a complete frame and load the icon without requiring a desktop."""
    pygame.init()
    try:
        screen = pygame.display.set_mode(WINDOW_SIZE)
        font = pygame.font.Font(None, 22)
        application = Application()
        from octopus_controller import app

        icon = pygame.image.load(Path(app.__file__).parent / "assets" / "octopus.png")
        header_icon = pygame.transform.smoothscale(icon, (48, 48))
        draw_scene(
            screen,
            application.central,
            False,
            font,
            pygame.font.Font(None, 38),
            header_icon,
        )
        assert icon.get_width() > 0
        assert screen.get_at((0, 0))[:3] == (16, 26, 39)
    finally:
        pygame.quit()


def test_assigned_experiment_captures_food(make_reaching_application) -> None:
    """The opening food is captured once enough adjacent sensors establish a grip."""
    application = make_reaching_application()
    for _ in range(600):
        application.advance(1 / 60)
    assert application.central.arm(0).grip is not None
    assert application.central.capture_count == 1


def test_main_starts_renders_and_quits(monkeypatch: pytest.MonkeyPatch) -> None:
    """Exercise the actual entry point, including icon loading and SDL cleanup.

    :param monkeypatch: Pytest fixture replacing the external event source.
    """
    from octopus_controller.app import main

    batches = iter([[], [pygame.event.Event(pygame.QUIT)]])

    def next_events() -> list[pygame.event.Event]:
        """Return one idle frame followed by a deterministic close request."""
        return next(batches)

    monkeypatch.setattr(pygame.event, "get", next_events)
    main([])
    assert not pygame.get_init()


def test_selection_assignments_and_drag_do_not_leak_between_arms() -> None:
    """Switching selection ends the previous drag and assignments stay arm-specific."""
    application = Application()
    original = application.central.arm(0).controller.target
    press(application, pygame.K_3)
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=(500, 200))
    )
    assert application.central.arm(2).controller.target == pytest.approx(
        application.camera.unproject((500, 200))
    )
    assert application.central.arm(0).controller.target == original
    press(application, pygame.K_TAB)
    target = application.controller.target
    application.handle_event(pygame.event.Event(pygame.MOUSEMOTION, pos=(600, 200)))
    assert application.controller.target == target
    press(application, pygame.K_x)
    assert not application.central.arm(3).active
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=(450, 300))
    )
    assert application.central.arm(3).active
    assert application.controller.target == pytest.approx(
        application.camera.unproject((450, 300))
    )


def test_paused_step_updates_all_and_selected_parameters_only(
    make_reaching_application,
) -> None:
    """Pause and step are global; changing geometry is local to the selected arm."""
    application = make_reaching_application()
    press(application, pygame.K_SPACE)
    before = [arm.controller.arm.points for arm in application.central.arms]
    application.advance(0.1)
    assert [arm.controller.arm.points for arm in application.central.arms] == before
    press(application, pygame.K_n)
    assert all(
        arm.controller.arm.points != pose
        for arm, pose in zip(application.central.arms, before)
    )
    press(application, pygame.K_8)
    press(application, pygame.K_RIGHTBRACKET)
    assert [
        arm.controller.arm.parameters.segment_count for arm in application.central.arms
    ] == [20] * 7 + [21]
    press(application, pygame.K_d)
    assert application.selected_index == 0
    assert all(
        arm.controller.arm.parameters.segment_count == 20
        for arm in application.central.arms
    )


def test_place_move_and_delete_objects_while_paused() -> None:
    """Scene editing refreshes local sensors without moving arms or their targets."""
    from octopus_controller.sensing import ObjectKind

    application = Application()
    before = application.controller.arm.points
    target = application.controller.target
    position = tuple(round(value) for value in application.camera.project(before[10]))
    press(application, pygame.K_f)
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=position)
    )
    assert application.controller.target == target
    assert application.central.arm(0).contacts
    assert application.environment.objects[-1].kind is ObjectKind.FOOD
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=3, pos=position)
    )
    application.handle_event(pygame.event.Event(pygame.MOUSEMOTION, pos=(40, 110)))
    application.handle_event(pygame.event.Event(pygame.MOUSEBUTTONUP, button=3))
    assert application.environment.objects[-1].centre == pytest.approx(
        application.camera.unproject((40, 110))
    )
    assert not application.central.arm(0).contacts
    assert application.controller.arm.points == before
    press(application, pygame.K_DELETE)
    assert len(application.environment.objects) == 0
    press(application, pygame.K_d)
    assert application.selected_object is None
    assert application.placement is None


def test_placement_tool_can_be_cancelled() -> None:
    """Repeating the placement key returns a click to normal target assignment."""
    application = Application()
    press(application, pygame.K_o)
    assert application.placement is not None
    press(application, pygame.K_o)
    assert application.placement is None
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=(600, 500))
    )
    assert application.controller.target == pytest.approx(
        application.camera.unproject((600, 500))
    )
    assert len(application.environment.objects) == 0


def test_obstacle_demonstrates_avoidance_and_reaches(make_reaching_application) -> None:
    """An explicitly populated scene produces a visible detour."""
    application = make_reaching_application()
    saw_avoidance = False
    for _ in range(600):
        application.advance(1 / 60)
        saw_avoidance |= application.central.arm(2).controller.avoiding
    assert saw_avoidance
    assert application.central.arm(2).controller.status == "Reached"
    assert all(
        arm.controller.distance <= 2 or arm.grip is not None
        for arm in application.central.arms
    )


def test_grasp_controls_release_and_paused_delete(make_reaching_application) -> None:
    """Keyboard carry controls and scene editing preserve consistent attachment state."""
    application = make_reaching_application()
    for _ in range(120):
        application.advance(1 / 60)
    arm = application.central.arm(0)
    assert arm.grip is not None
    press(application, pygame.K_t)
    assert arm.retracting
    press(application, pygame.K_x)
    assert arm.grip is not None and not arm.active
    press(application, pygame.K_g)
    assert arm.grip is None
    original = application.environment.objects[0].centre
    application.central.assign_reach(0, original)
    for _ in range(120):
        application.advance(1 / 60)
    assert arm.grip is not None
    press(application, pygame.K_SPACE)
    application.selected_object = arm.grip.object_id
    press(application, pygame.K_DELETE)
    assert arm.grip is None
    assert all(obj.identifier != 1 for obj in application.environment.objects)


def test_scenario_play_pause_and_restart() -> None:
    """Loaded setups wait for play, move assigned arms and restart reproducibly."""
    from octopus_controller.scenario import load_scenario

    path = Path(__file__).resolve().parents[1] / "scenarios" / "two-targets.json"
    application = Application(load_scenario(path))
    initial = [arm.controller.arm.points for arm in application.central.arms]
    objects = application.environment.objects
    assert application.paused
    application.advance(0.1)
    assert [arm.controller.arm.points for arm in application.central.arms] == initial
    press(application, pygame.K_SPACE)
    for _ in range(30):
        application.advance(1 / 60)
    moved = [arm.controller.arm.points for arm in application.central.arms]
    assert all((pose != initial[i]) == (i in (0, 2, 4)) for i, pose in enumerate(moved))
    application.environment.move(1, (40, 110))
    application.selected_index = 2
    press(application, pygame.K_RIGHTBRACKET)
    application.dragging = True
    application.selected_object = 1
    press(application, pygame.K_d)
    assert application.paused
    assert application.central.simulation_seconds == 0
    assert application.central.capture_count == 0
    assert application.environment.objects == objects
    assert not application.dragging and application.selected_object is None
    assert application.selected_index == 0
    assert [arm.controller.arm.points for arm in application.central.arms] == initial
    press(application, pygame.K_SPACE)
    for _ in range(30):
        application.advance(1 / 60)
    assert [arm.controller.arm.points for arm in application.central.arms] == moved


def test_main_loads_scenario(monkeypatch: pytest.MonkeyPatch) -> None:
    """The command-line scenario reaches the renderer paused with its assignments."""
    from octopus_controller import app

    path = Path(__file__).resolve().parents[1] / "scenarios" / "two-targets.json"
    batches = iter([[], [pygame.event.Event(pygame.QUIT)]])
    monkeypatch.setattr(pygame.event, "get", lambda: next(batches))
    frames = []
    monkeypatch.setattr(app, "draw_scene", lambda *args: frames.append(args))
    app.main([str(path)])
    assert len(frames) == 1
    assert frames[0][2] is True
    assert frames[0][1].arm(2).controller.target == (620, 460)
    assert not pygame.get_init()


def test_main_rejects_bad_scenario_before_display(tmp_path: Path, capsys) -> None:
    """A bad setup gives a useful command-line error without opening SDL."""
    from octopus_controller.app import main

    path = tmp_path / "invalid.json"
    path.write_text(
        '{"version": 1, "arms": [{"number": 3, "target": {"food": "missing"}}]}'
    )
    with pytest.raises(SystemExit) as error:
        main([str(path)])
    assert error.value.code == 2
    assert "Arm 3 references unknown food" in capsys.readouterr().err
    assert not pygame.get_init()


def test_picker_load_cancel_and_invalid_file(make_reaching_application, tmp_path):
    """Modal input freezes movement, preserves cancellation and loads transactionally."""
    from octopus_controller.view import LOAD_SCENARIO_BUTTON

    path = tmp_path / "reef.json"
    path.write_text('{"version": 1, "name": "New reef"}')
    application = make_reaching_application()
    application.scenario_directory = tmp_path
    application.advance(0.1)
    central = application.central
    before = central.simulation_seconds
    application.handle_event(
        pygame.event.Event(
            pygame.MOUSEBUTTONDOWN, button=1, pos=LOAD_SCENARIO_BUTTON.center
        )
    )
    assert application.picker is not None
    application.advance(30)
    assert central.simulation_seconds == before
    press(application, pygame.K_SPACE)
    assert not application.paused
    assert press(application, pygame.K_ESCAPE)
    assert application.picker is None and application.central is central
    application.open_scenario()
    press(application, pygame.K_RETURN)
    assert application.picker is None
    assert application.scenario_name == "New reef" and application.paused
    assert application.central.simulation_seconds == 0
    assert application.central.capture_count == 0
    assert application.selected_index == 0
    press(application, pygame.K_d)
    assert application.scenario_name == "New reef"
    central = application.central
    path.write_text('{"version": 99}')
    application.open_scenario()
    press(application, pygame.K_RETURN)
    assert application.central is central
    assert application.load_error
    assert press(application, pygame.K_ESCAPE)
    assert application.load_error is None


@pytest.mark.parametrize("modifier", [pygame.KMOD_CTRL, pygame.KMOD_GUI])
def test_picker_shortcut_and_quit(modifier):
    """Opening the picker cannot also place an obstacle, and Quit stays responsive."""
    application = Application()
    application.handle_event(
        pygame.event.Event(pygame.KEYDOWN, key=pygame.K_o, mod=modifier)
    )
    assert application.picker is not None and application.placement is None
    assert not application.handle_event(pygame.event.Event(pygame.QUIT))


def test_main_renders_picker_and_loads_without_blocking(monkeypatch, tmp_path):
    """The real loop renders multiple picker frames, then loads and updates its caption."""
    from octopus_controller import app

    path = tmp_path / "reef.json"
    path.write_text('{"version": 1, "name": "Live reef"}')
    monkeypatch.chdir(tmp_path)
    batches = iter(
        [
            [pygame.event.Event(pygame.KEYDOWN, key=pygame.K_o, mod=pygame.KMOD_CTRL)],
            [],
            [pygame.event.Event(pygame.KEYDOWN, key=pygame.K_RETURN)],
            [pygame.event.Event(pygame.QUIT)],
        ]
    )
    monkeypatch.setattr(pygame.event, "get", lambda: next(batches))
    frames, captions = [], []
    real_draw = app.draw_scene

    def draw(*args):
        frames.append(args)
        real_draw(*args)

    monkeypatch.setattr(app, "draw_scene", draw)
    monkeypatch.setattr(pygame.display, "set_caption", captions.append)
    app.main([])
    assert len(frames) == 3
    assert frames[0][1].simulation_seconds == 0
    assert frames[-1][11] == "Live reef"
    assert frames[-1][2] is True
    assert captions[-1].endswith("Live reef")


@pytest.mark.parametrize("paused", [False, True])
def test_save_current_scene_keeps_live_state_and_restart(tmp_path, paused):
    from octopus_controller.dialogs import OPEN_BUTTON
    from octopus_controller.scenario import load_scenario
    from octopus_controller.view import SAVE_SCENARIO_BUTTON

    application = Application()
    application.scenario_directory = tmp_path
    application.paused = paused
    application.selected_index = 4
    central = application.central
    central.assign_reach(4, (350, 650))
    application.handle_event(
        pygame.event.Event(
            pygame.MOUSEBUTTONDOWN, button=1, pos=SAVE_SCENARIO_BUTTON.center
        )
    )
    assert application.picker.saving
    application.advance(10)
    assert central.simulation_seconds == 0
    application.handle_event(pygame.event.Event(pygame.TEXTINPUT, text="snapshot.json"))
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=OPEN_BUTTON.center)
    )
    assert application.picker is None
    assert application.central is central and application.paused == paused
    assert application.selected_index == 4 and application.scenario is None
    assert application.save_notice == "Saved snapshot.json"
    assert load_scenario(tmp_path / "snapshot.json").arms[4].target == (350, 650)


def test_failed_save_stays_in_picker_and_cancel_is_safe(monkeypatch, tmp_path):
    from octopus_controller import app

    application = Application()
    application.scenario_directory = tmp_path

    def fail(*args, **kwargs):
        raise PermissionError("Read-only folder")

    monkeypatch.setattr(app, "save_scenario", fail)
    application.handle_event(
        pygame.event.Event(pygame.KEYDOWN, key=pygame.K_s, mod=pygame.KMOD_GUI)
    )
    assert application.picker.saving
    press(application, pygame.K_RETURN)
    assert application.picker is not None
    assert application.picker.result is None
    assert application.picker.error == "Read-only folder"
    assert not list(tmp_path.iterdir())
    press(application, pygame.K_ESCAPE)
    assert application.picker is None and application.paused


def test_clear_button_matches_empty_startup_and_forgets_loaded_setup():
    """Clear resets geometry, assignments, objects, playback, history and UI state."""
    from octopus_controller.organism import DEFAULT_PARAMETERS
    from octopus_controller.scenario import parse_scenario
    from octopus_controller.sensing import ObjectKind
    from octopus_controller.view import CLEAR_SCENARIO_BUTTON

    application = Application(
        parse_scenario(
            {
                "version": 1,
                "name": "Populated",
                "body": [300, 400],
                "defaults": {"segment_count": 25},
                "food": [{"position": [300, 250]}],
                "obstacles": [{"position": [500, 500]}],
                "arms": [{"number": 1, "target": {"position": [300, 250]}}],
            }
        )
    )
    press(application, pygame.K_SPACE)
    application.advance(0.1)
    application.central.capture_count = 2
    application.selected_index = 4
    application.selected_object = 1
    application.placement = ObjectKind.FOOD
    application.dragging = application.dragging_object = True
    application.load_error = "old error"
    application.save_notice = "old save"
    application.handle_event(
        pygame.event.Event(
            pygame.MOUSEBUTTONDOWN, button=1, pos=CLEAR_SCENARIO_BUTTON.center
        )
    )
    startup = Application()
    assert application.scenario is None
    assert application.scenario_name == startup.scenario_name == "Empty scenario"
    assert application.camera == startup.camera
    assert application.central.centre == startup.central.centre
    assert application.environment.objects == startup.environment.objects == ()
    assert application.paused and startup.paused
    assert application.central.capture_count == 0
    assert not application.central.capture_reports
    assert application.central.simulation_seconds == application.accumulator == 0
    assert application.selected_index == 0 and application.selected_object is None
    assert application.placement is application.picker is None
    assert not application.dragging and not application.dragging_object
    assert application.load_error is application.save_notice is None
    for arm, initial in zip(application.central.arms, startup.central.arms):
        assert arm.controller.arm.parameters == DEFAULT_PARAMETERS
        assert arm.controller.arm.points == initial.controller.arm.points
        assert not arm.active and arm.grip is None and not arm.contacts
    press(application, pygame.K_d)
    assert not application.environment.objects and application.scenario is None
    assert all(not arm.active for arm in application.central.arms)


def test_empty_startup_stays_in_default_posture_when_played():
    application = Application()
    before = [a.controller.arm.points for a in application.central.arms]
    press(application, pygame.K_SPACE)
    application.advance(0.1)
    assert [a.controller.arm.points for a in application.central.arms] == before
    assert application.environment.objects == ()


@pytest.mark.parametrize("paused", [False, True])
def test_rename_save_reload_and_clear(tmp_path, paused):
    from octopus_controller.dialogs import OPEN_BUTTON
    from octopus_controller.scenario import load_scenario
    from octopus_controller.view import SCENARIO_NAME_BUTTON

    application = Application()
    application.paused = paused
    application.scenario_directory = tmp_path
    central = application.central
    application.handle_event(
        pygame.event.Event(
            pygame.MOUSEBUTTONDOWN, button=1, pos=SCENARIO_NAME_BUTTON.center
        )
    )
    assert application.name_prompt.text == "Empty scenario"
    application.advance(30)
    assert central.simulation_seconds == 0
    application.handle_event(pygame.event.Event(pygame.TEXTINPUT, text="My reef 🐙"))
    press(application, pygame.K_RETURN)
    assert application.scenario_name == "My reef 🐙"
    assert application.name_prompt is None
    assert application.paused == paused and application.central is central
    press(application, pygame.K_d)
    assert application.scenario_name == "My reef 🐙"
    application.open_scenario(saving=True)
    application.handle_event(
        pygame.event.Event(pygame.TEXTINPUT, text="different-filename.json")
    )
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=OPEN_BUTTON.center)
    )
    path = tmp_path / "different-filename.json"
    assert load_scenario(path).name == "My reef 🐙"
    application.clear()
    assert application.scenario_name == "Empty scenario"
    application.load_selected_scenario(path)
    assert application.scenario_name == "My reef 🐙"


def test_rename_blank_cancel_and_quit():
    from octopus_controller.view import SCENARIO_NAME_BUTTON

    application = Application()
    application.handle_event(
        pygame.event.Event(
            pygame.MOUSEBUTTONDOWN, button=1, pos=SCENARIO_NAME_BUTTON.center
        )
    )
    application.handle_event(pygame.event.Event(pygame.TEXTINPUT, text="   "))
    press(application, pygame.K_RETURN)
    assert application.name_prompt.error
    assert application.scenario_name == "Empty scenario"
    assert not application.handle_event(pygame.event.Event(pygame.QUIT))
    assert press(application, pygame.K_ESCAPE)
    assert application.name_prompt is None
    assert application.scenario_name == "Empty scenario"


def test_hazard_placement_preserves_assignment():
    """H places a traversable hazard without redirecting the selected arm."""
    from octopus_controller.sensing import ObjectKind

    application = Application()
    target = application.controller.target
    press(application, pygame.K_h)
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=(600, 300))
    )
    hazard = application.environment.objects[-1]
    assert hazard.kind is ObjectKind.HAZARD
    assert hazard.centre == pytest.approx(application.camera.unproject((600, 300)))
    assert application.controller.target == target


def test_history_pauses_filters_scrolls_and_consumes_scene_input():
    """Inspection cannot assign targets; closing restores the previous playback state."""
    from octopus_controller.view import (
        HISTORY_ARM,
        HISTORY_BUTTON,
        HISTORY_CATEGORY,
        HISTORY_LATEST,
        MESSAGE_PANEL,
    )

    application = Application()
    for index in range(40):
        application.activity.record(index, "Food", (0,), f"Capture {index}")
    application.paused = False
    target = application.controller.target
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=HISTORY_BUTTON.center)
    )
    assert application.history_open and application.paused
    application.advance(1)
    assert application.central.simulation_seconds == 0
    application.handle_event(pygame.event.Event(pygame.MOUSEWHEEL, y=1))
    assert application.message_scroll is not None
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=WORLD.center)
    )
    assert application.controller.target == target
    for button in (HISTORY_ARM, HISTORY_CATEGORY):
        application.handle_event(
            pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=button.center)
        )
    assert application.history_arm == 0
    assert application.history_category == "Food"
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=HISTORY_LATEST.center)
    )
    assert application.message_scroll is None
    assert press(application, pygame.K_ESCAPE)
    assert not application.history_open and not application.paused
    assert WORLD.bottom < MESSAGE_PANEL.top
    application.restart()
    assert not application.activity.events


def test_loaded_scene_centres_body_and_fits_full_arm_reach() -> None:
    """A displaced, large scenario fits without rewriting its model coordinates."""
    from octopus_controller.scenario import parse_scenario

    scenario = parse_scenario(
        {
            "version": 1,
            "body": [1200, -300],
            "defaults": {"segment_count": 40, "segment_length": 30},
            "food": [{"position": [1200, -500]}],
        }
    )
    application = Application(scenario)
    camera = application.camera
    assert camera.project(application.central.centre) == pytest.approx(WORLD.center)
    assert application.central.centre == (1200, -300)
    assert application.environment.objects[0].centre == (1200, -500)
    for arm in application.central.arms:
        geometry = arm.controller.arm
        length = geometry.parameters.segment_count * geometry.parameters.segment_length
        # Straightening in any cardinal direction cannot escape the fitted view.
        for dx, dy in [(length, 0), (-length, 0), (0, length), (0, -length)]:
            assert WORLD.collidepoint(
                camera.project((geometry.base[0] + dx, geometry.base[1] + dy))
            )
        assert all(WORLD.collidepoint(camera.project(p)) for p in geometry.points)
    assert camera.unproject(camera.project((1234, -567))) == pytest.approx((1234, -567))
    assert application.central.simulation_seconds == 0
    application.restart()
    assert application.camera == camera


def test_fitted_view_converts_clicks_and_drags_back_to_world_coordinates() -> None:
    """Targets, placement and object editing all use the inverse display transform."""
    from octopus_controller.scenario import parse_scenario
    from octopus_controller.sensing import ObjectKind

    application = Application(parse_scenario({"version": 1, "body": [1500, -200]}))
    position = (WORLD.centerx + 50, WORLD.centery - 50)
    expected = application.camera.unproject(position)
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=position)
    )
    assert application.controller.target == pytest.approx(expected)
    application.handle_event(pygame.event.Event(pygame.MOUSEBUTTONUP, button=1))
    application.placement = ObjectKind.FOOD
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=1, pos=position)
    )
    assert application.environment.objects[0].centre == pytest.approx(expected)
    application.handle_event(
        pygame.event.Event(pygame.MOUSEBUTTONDOWN, button=3, pos=position)
    )
    assert application.dragging_object
    application.handle_event(pygame.event.Event(pygame.MOUSEMOTION, pos=(-100, 1000)))
    assert application.environment.objects[0].centre == pytest.approx(
        application.camera.unproject((WORLD.left, WORLD.bottom - 1))
    )
    assert application.central.simulation_seconds == 0


@pytest.mark.parametrize("speed", (2, 4, 8))
def test_playback_speed_preserves_model_ticks(speed):
    """Accelerated reef playback must reproduce the complete normal-speed model."""
    from octopus_controller.scenario import load_scenario

    scenario = load_scenario("scenarios/reef-forage-extended.json")
    normal, fast = Application(scenario), Application(scenario)
    normal.paused = fast.paused = False
    while fast.playback_speed != speed:
        press(fast, pygame.K_v)
    for _ in range(60 * speed):
        normal.advance(1 / 60)
    for _ in range(60):
        fast.advance(1 / 60)
    assert fast.central.simulation_seconds == normal.central.simulation_seconds
    assert fast.central.capture_reports == normal.central.capture_reports
    assert fast.central.conflicts.events == normal.central.conflicts.events
    assert fast.central.priority.reports == normal.central.priority.reports
    for accelerated, baseline in zip(fast.central.arms, normal.central.arms):
        assert accelerated.controller.arm.angles == baseline.controller.arm.angles
        assert accelerated.state == baseline.state
        assert accelerated.grip == baseline.grip
        assert (
            accelerated.controller.hazard.exposure_seconds
            == baseline.controller.hazard.exposure_seconds
        )
    assert fast.environment.objects == normal.environment.objects
    fast.paused = True
    before = fast.central.simulation_seconds
    press(fast, pygame.K_n)
    assert fast.central.simulation_seconds == pytest.approx(before + SIMULATION_STEP)


def test_empty_scene_centres_body_on_startup_and_restart():
    """Empty scenes use the same fitted camera without moving model coordinates."""
    application = Application()
    for _ in range(2):
        assert application.camera.project(application.central.centre) == pytest.approx(
            WORLD.center
        )
        for arm in application.central.arms:
            assert all(
                WORLD.collidepoint(application.camera.project(p))
                for p in arm.controller.arm.points
            )
        application.restart()
