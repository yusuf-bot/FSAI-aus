"""Runs every event on its track with a perfect camera and checks the car stops.

Usage:  python3 test_missions.py
"""
from stress_test import CAR_HALF_WIDTH, run

TESTS = [("acceleration", "acceleration", None),
         ("skidpad", "skidpad", None),
         ("trackdrive", "small_track", 10),
         ("autocross", "small_track", 1),
         ("autocross", "rectangle", 1),
         ("autocross", "comp_2021", 1),
         ("autocross", "peanut", 1),
         ("autocross", "boa_constrictor", 1),
         ("autocross", "garden_light", 1),
         ("autocross", "its_a_mess", 1),
         ("autocross", "rand", 1),
         ("autocross", "hairpins_increasing_difficulty", 1)]


def main():
    print(f"{'event':14}{'track':32}{'result':>16}{'stopped past finish':>21}{'closest cone':>14}")
    for mission, track, laps in TESTS:
        planner, closest, result = run(f"../tracks/{track}.csv", (0, 0, 0, 0), laps=laps,
                                       mission=mission, limit=900)
        past = "-" if planner.past_finish is None else f"{planner.past_finish:.1f} m"
        note = "" if closest > CAR_HALF_WIDTH else "  (touched)"
        print(f"{mission:14}{track:32}{result:>16}{past:>21}{closest:>12.2f} m{note}",
              flush=True)


if __name__ == "__main__":
    main()
