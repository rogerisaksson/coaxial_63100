"""The suites run first, CI's red at their head: written by host/tools/dev/ci.py, not by hand.

Then those that regressed before: a regression stops a run at once. Each is a suite's file name as CI's log
spells it, read back by `ci.led`."""

#: Suites with prior CI or local regressions, scheduled right after structural checks so a regression stops the run at once:
#: what GitHub's last host run left red is laid at its head at every commit (tools/dev/ci.py, the pre-commit).
FAILED_FIRST = ('test_heli700.py', 'test_heli700_flown.py', 'test_turn_entry.py',
                'test_heliquad_built.py', 'test_walked.py', 'test_views_jitter.py',
                'test_introspect.py', 'test_vectorized.py', 'test_daq_api.py', 'test_hotswap.py',
                'test_depends.py', 'test_views_grove.py', 'test_relief.py', 'test_views_flying.py',
                'test_registry.py', 'test_workflow.py', 'test_move_handover.py',
                'test_controller.py', 'test_simulated.py', 'test_sensorless.py',
                'test_views_kitty.py', 'test_se3_core.py', 'test_views_plane.py', 'test_ci.py',
                'test_sight.py', 'test_errands.py', 'test_wear.py', 'test_floor.py',
                'test_docks.py', 'test_placed.py', 'test_smart.py', 'test_atlas.py',
                'test_structure.py', 'test_views_quad.py', 'test_quad_streams.py',
                'test_platform.py', 'test_views_terminal.py', 'test_layout.py',
                'test_helicopter.py', 'test_views_drawing.py', 'test_ground.py',
                'test_views_tube.py', 'test_views_apps.py', 'test_mcp.py', 'test_views_face.py',
                'test_views_atlas.py', 'test_native_heat.py', 'test_sysid.py', 'test_ortho.py',
                'test_wasd.py', 'test_scenarios.py', 'test_chair_seated.py', 'test_sysid_live.py',
                'test_leap.py', 'test_kernel.py', 'test_world_core.py', 'test_ortho_texts.py',
                'test_camera.py', 'test_quick.py', 'test_tick.py', 'test_engrams.py',
                'test_wayfinder.py', 'test_views_built.py', 'test_ported.py', 'test_situation.py',
                'test_thermal_app.py', 'test_wrench.py', 'test_stiction.py', 'test_wbc_core.py',
                'test_ollama_runner.py', 'test_native.py', 'test_mirrors.py', 'test_dsp.py',
                'test_gaze.py', 'test_replays.py', 'test_bedside.py', 'test_substrate.py',
                'test_vault.py', 'test_emulator.py')
