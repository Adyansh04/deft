"""The look randomizer draws new lights and part colours (needs USD and ROS: the simulator's)."""

import pytest

CFG = {
    'light_intensity': [500.0, 2000.0],
    'light_color_variation': 0.15,
    'part_colour': [0.05, 0.95],
}


def test_look_draws_a_light_and_part_colours_in_their_ranges():
    # Skipped in the test, not on import: ROS's launch_testing pytest plugin imports every module of
    # the folder, and a skip raised there ends the whole collection.
    pxr = pytest.importorskip('pxr')
    pytest.importorskip('rclpy')
    import world
    from pxr import Usd, UsdGeom, UsdLux, UsdShade

    stage = Usd.Stage.CreateInMemory()
    UsdLux.DomeLight.Define(stage, '/World/DomeLight').CreateIntensityAttr(1000.0)
    UsdGeom.Xform.Define(stage, '/World/Task/shaft')
    shader = UsdShade.Shader.Define(stage, '/World/Task/shaft/Looks/body/surface')
    shader.CreateInput('diffuseColor', pxr.Sdf.ValueTypeNames.Color3f).Set((0.5, 0.5, 0.5))
    look = world.LookRandomizer(stage, ['/World/Task/shaft'], CFG, seed=3)
    seen = set()
    for _ in range(5):
        look.randomize()
        light = UsdLux.DomeLight(stage.GetPrimAtPath('/World/DomeLight'))
        assert 500.0 <= light.GetIntensityAttr().Get() <= 2000.0
        assert all(0.85 <= c <= 1.0 for c in light.GetColorAttr().Get())
        shader = UsdShade.Shader(stage.GetPrimAtPath('/World/Task/shaft/Looks/body/surface'))
        colour = tuple(shader.GetInput('diffuseColor').Get())
        assert all(0.05 <= c <= 0.95 for c in colour)
        seen.add(colour)
    assert len(seen) == 5
