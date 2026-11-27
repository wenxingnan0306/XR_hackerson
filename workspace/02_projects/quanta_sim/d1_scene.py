"""Approximate D1 layout for visual inspection and controller development."""
import mujoco

from import_robot import prepare_simulation, robot_spec


def make_scene():
    spec = prepare_simulation(robot_spec())
    world = spec.worldbody
    world.add_light(pos=[0.5, 0, 2.5], dir=[0, 0, -1])
    world.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE,
                   size=[2, 2, 0.1], rgba=[0.85, 0.85, 0.85, 1], contype=2, conaffinity=1)
    world.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                   pos=[0.77, 0, 0.69], size=[0.43, 0.6, 0.04],
                   rgba=[0.72, 0.63, 0.51, 1], contype=2, conaffinity=1)

    # Basket walls are separate collision shapes so objects can enter the basket.
    for name, y, colour in (("A", 0.27, [0.8, 0.12, 0.12, 1]),
                            ("B", -0.27, [0.12, 0.25, 0.8, 1])):
        basket = world.add_body(name="basket_" + name, pos=[0.52, y, 0.73])
        for part, pos, size in (
            ("bottom", [0, 0, 0.005], [0.10, 0.10, 0.005]),
            ("front", [0.095, 0, 0.055], [0.005, 0.10, 0.05]),
            ("back", [-0.095, 0, 0.055], [0.005, 0.10, 0.05]),
            ("left", [0, 0.095, 0.055], [0.10, 0.005, 0.05]),
            ("right", [0, -0.095, 0.055], [0.10, 0.005, 0.05]),
        ):
            basket.add_geom(name=name + "_" + part, type=mujoco.mjtGeom.mjGEOM_BOX,
                            pos=pos, size=size, rgba=colour, contype=2, conaffinity=3)

    # Primitive shapes are provisional stand-ins until measured assets are available.
    categories = (
        ("screw_box", 3, [0.04, 0.03, 0.015], [0.8, 0.85, 0.9, 0.7]),
        ("driver_box", 3, [0.04, 0.03, 0.015], [0.12, 0.12, 0.13, 1]),
        ("tape", 5, [0.025, 0.025, 0.012], [0.92, 0.87, 0.65, 1]),
        ("scissors", 5, [0.055, 0.012, 0.008], [0.7, 0.18, 0.16, 1]),
        ("pliers", 5, [0.055, 0.012, 0.008], [0.22, 0.25, 0.28, 1]),
    )
    for column, (category, count, size, colour) in enumerate(categories):
        for item in range(count):
            body = world.add_body(name=f"{category}_{item}",
                                  pos=[0.8 + 0.09 * (item % 3),
                                       0.44 - 0.22 * column + 0.07 * (item // 3),
                                       0.73 + size[2]])
            body.add_freejoint()
            body.add_geom(name=f"{category}_{item}_geom", type=mujoco.mjtGeom.mjGEOM_BOX,
                          size=size, mass=0.08, rgba=colour, contype=2, conaffinity=3)
    return spec.compile()


if __name__ == "__main__":
    model = make_scene()
    print(f"D1 initial scene loaded: {model.nbody} bodies, {model.ngeom} geometries")
