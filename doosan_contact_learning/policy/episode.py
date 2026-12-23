"""T39 H1 screens. Only projected observations are visible to this module."""
from copy import deepcopy
from dataclasses import dataclass
from math import hypot, isfinite

import numpy as np

from . import baselines, candidates, placement, surface


@dataclass
class Menu:
    commands: dict
    rejected: dict
    costs: dict
    phase: str = "screen"
    peg_result: object = None

    def choose(self, view, context, method):
        if len(self.commands) < 2:
            return next(iter(self.commands), None)
        if self.peg_result is not None:
            _, _, analytic, model = context
            return baselines.rank(method, self.peg_result, "peg", view, analytic,
                                  model.base["example_limits"]).choice
        return min(self.commands, key=lambda k: (self.costs[k], k))


def screen(task, method, view, context, index):
    if method not in ("B1", "B2") or task not in ("peg", "placement", "surface"):
        raise ValueError("unknown comparison")
    nominal = method == "B1"
    if view is None:
        return Menu({}, {"input": "invalid_observation"}, {}, "missing")
    if task == "peg":
        _, cfg, _, model = context
        result = candidates.screen(task, cfg, view, candidates.propose(task,cfg), model,
                                   omit_geometry_error=nominal)
        return Menu({c.action.action_id:c.action for c in result.allowed},
                    {c.action.action_id:c.reasons[0] for c in result.checks if c.reasons},
                    {}, peg_result=result)

    cfg, model = context
    vision = view["vision"]["values"][-1]
    x, y, _ = vision["tip_m"]
    width = vision["half_width_m"]
    if not all(isfinite(v) and v >= 0 for v in (*width, vision["half_angle_rad"])):
        return Menu({}, {"input":"invalid_geometry"}, {}, "missing")
    menu = Menu({}, {}, {})
    if task == "surface":
        if -vision["axis"][2] < .7:
            return Menu({}, dict.fromkeys(surface.MENU, "invalid_axis"), {})
        # Keep the calibrated residual radius. Legacy scale=0 also deletes it.
        adjusted = deepcopy(view)
        if nominal:
            adjusted["vision"]["values"][-1].update(half_width_m=[0.]*3, half_angle_rad=0.)
        for name, cmd in surface.MENU.items():
            margin, pred = surface.assess(adjusted, name, model, cfg)
            if not isfinite(margin) or not np.isfinite(pred).all():
                raise ValueError("invalid prediction")
            if margin < 0:
                menu.rejected[name] = "path_or_load_margin"
                continue
            speed, target, side = cmd
            geo = abs(y+side*.1)/.0001+abs(target-.3)/.1-speed/.048
            menu.costs[name] = geo-.1*margin+abs(pred[-1,0]-.3)
            menu.commands[name] = cmd
        return menu

    # Slot identification covers entry only. The shared follower is observation-driven.
    if index:
        delta = placement.follow(view)
        if delta is None:
            return Menu({}, {"follow":"invalid_yaw"}, {}, "follow")
        return Menu({"follow":delta}, {}, {}, "follow")
    commands = placement.commands(view)
    if not commands:
        return Menu({}, dict.fromkeys(placement.MENU,"invalid_yaw"), {})
    adjusted = deepcopy(view)
    if nominal:
        adjusted["vision"]["values"][-1]["half_width_m"] = [0.]*3
    checks, _ = placement.decide(adjusted, cfg, model)
    for name, delta in commands.items():
        check = checks[name]
        if not isfinite(check["margin"]):
            raise ValueError("invalid prediction")
        if not check["allowed"]:
            menu.rejected[name] = "load" if check["load_margin"] < 0 else "lateral"
            continue
        geo = hypot(x+delta[0],y+delta[1])/cfg["max_offset_m"]-delta[2]/.00075
        menu.costs[name] = geo-.1*check["margin"]
        menu.commands[name] = delta
    return menu
