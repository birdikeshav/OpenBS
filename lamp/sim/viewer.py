"""3D matplotlib view of the lamp, with joint sliders and trajectory playback.

Drawing uses lamp.kinematics.forward, so the picture always matches the
maths the robot runs. Sliders show degrees; everything else is radians.
"""

from __future__ import annotations

import math

import numpy as np

from lamp.config import ARM_JOINTS
from lamp.kinematics import LampKinematics

LINK_STYLE = [  # (from point, to point, colour, width)
    (0, 1, "royalblue", 8),   # upper arm
    (1, 2, "royalblue", 8),   # forearm
    (2, 3, "orange", 12),     # head
]


def show(kin: LampKinematics, pose=None, target=None, path=None, trajectory=None,
         interval_ms: int = 40, block: bool = True):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from matplotlib.widgets import Slider

    pose = np.asarray(kin.config.neutral_pose if pose is None else pose, dtype=float)
    g = kin.config.geometry
    span = g.upper_arm + g.forearm + g.head_length

    fig = plt.figure(figsize=(9, 8))
    ax = fig.add_subplot(111, projection="3d")
    ax.set_title("OpenBS lamp")
    ax.set_xlim(-span, span)
    ax.set_ylim(-span, span)
    ax.set_zlim(0, g.shoulder_height + span)
    ax.set_xlabel("x forward (m)")
    ax.set_ylabel("y left (m)")
    ax.set_zlabel("z up (m)")
    ax.set_box_aspect((2 * span, 2 * span, g.shoulder_height + span))

    ax.plot([0, 0], [0, 0], [0, g.shoulder_height], color="black", linewidth=8)

    links = [ax.plot([], [], [], color=c, linewidth=w)[0] for _, _, c, w in LINK_STYLE]
    joints = ax.scatter([], [], [], color="red", s=50)
    (gaze,) = ax.plot([], [], [], color="gold", linestyle=":", linewidth=2)

    if target is not None:
        ax.scatter(*[[v] for v in target], color="green", marker="*", s=200, label="target")
    if path is not None:
        p = np.asarray(path)
        ax.plot(p[:, 0], p[:, 1], p[:, 2], "--", color="green", linewidth=1.5, label="head path")
    if target is not None or path is not None:
        ax.legend()

    fig.subplots_adjust(bottom=0.28)
    sliders = []
    for i, name in enumerate(ARM_JOINTS):
        j = kin.config.joint(name)
        s_ax = fig.add_axes([0.20, 0.20 - 0.05 * i, 0.65, 0.03])
        sliders.append(Slider(s_ax, name, math.degrees(j.min), math.degrees(j.max),
                              valinit=math.degrees(pose[i])))

    def draw(q):
        st = kin.forward(q)
        pts = st.points
        for line, (a, b, _, _) in zip(links, LINK_STYLE):
            line.set_data_3d(pts[[a, b], 0], pts[[a, b], 1], pts[[a, b], 2])
        joints._offsets3d = (pts[:, 0], pts[:, 1], pts[:, 2])
        end = st.head + st.look_direction * span
        gaze.set_data_3d([st.head[0], end[0]], [st.head[1], end[1]], [st.head[2], end[2]])
        fig.canvas.draw_idle()

    playing = {"on": False}

    def on_slider(_):
        if not playing["on"]:
            draw(np.radians([s.val for s in sliders]))

    for s in sliders:
        s.on_changed(on_slider)
    draw(pose)

    anim = None
    if trajectory is not None and len(trajectory):
        traj = np.asarray(trajectory)

        def step(k):
            playing["on"] = True
            for s, v in zip(sliders, np.degrees(traj[k])):
                s.set_val(v)
            draw(traj[k])
            playing["on"] = False
            return links

        anim = FuncAnimation(fig, step, frames=len(traj), interval=interval_ms,
                             repeat=False, blit=False)

    fig._openbs_anim = anim  # keep a reference or matplotlib drops the animation
    plt.show(block=block)
    return fig
