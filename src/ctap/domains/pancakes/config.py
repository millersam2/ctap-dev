"""The pancake breakfast's config: one world. Times in minutes, rates per hour."""

from __future__ import annotations

from dataclasses import dataclass

from ...core.config import doc


@dataclass(frozen=True, kw_only=True)
class PancakesConfig:
    # the household
    n_people: int = doc(2, "people at home, each at their own seat; each wants pancakes and asks for water")
    orders: tuple[tuple[float, float], ...] = doc(
        ((0.0, 30.0), (10.0, 45.0)), "per person: (release, due) of their pancake order, in minutes"
    )
    end_min: float = doc(90.0, "E: requests arrive during the first this many minutes")
    # requests
    rate_water_per_h: float = doc(1.8, "water requests per person per hour")
    rate_scale: float = doc(1.0, "multiplies the request rate")
    max_open_per_person: int = doc(3, "L: requests one person can have open at once; more merge (an overflow)")
    # busy times and appliance times
    t_mix: float = doc(2.0, "mix the batter at the counter")
    t_griddle: float = doc(8.0, "griddle at the stove (the robot is committed throughout)")
    t_start_oven: float = doc(0.25, "switch the oven on")
    t_preheat: float = doc(10.0, "the oven heats up on its own")
    t_load_oven: float = doc(0.5, "put the batter in the oven")
    t_bake: float = doc(15.0, "it bakes on its own")
    t_plate: float = doc(0.5, "plate the pancakes")
    t_serve: float = doc(0.5, "serve them at the table")
    t_fill: float = doc(0.5, "fill a glass of water at the counter")
    t_give: float = doc(0.25, "hand the glass over at the person's seat")
    t_set_glass: float = doc(0.25, "set a filled glass down at a seat")
    t_pour_out: float = doc(0.25, "pour a filled glass out at the counter (frees the robot's hands)")
    # travel
    t_counter_table: float = doc(0.5, "move between the counter and the table")
    t_counter_seat: float = doc(1.0, "move between the counter and a seat")
    t_table_seat: float = doc(0.75, "move between the table and a seat")
    t_seat_seat: float = doc(0.25, "move between two seats")

    @property
    def rate_per_min(self) -> float:
        """lambda_0: all people together, per minute."""
        return self.n_people * self.rate_water_per_h * self.rate_scale / 60.0
