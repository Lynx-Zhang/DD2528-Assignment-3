"""Missions for the four-robot WMS demo (zero-based cells, 7 rows x 6 columns).

     0    1    2    3    4    5     conveyor belt cells 1-4 on the top wall
     6    7    8    9   10   11
    12  [13]  14   15  [16]  17     [n] = shelf
    18  [19]  20   21  [22]  23
    24  [25]  26   27  [28]  29
    30   31   32   33   34   35
    36   37   38   39   40   41     parking, with chargers at 38 and 39

Columns 0 and 5 are single-lane aisles, columns 2-3 a two-lane aisle, and rows
1 and 5 connect them. Robots keep the list order as priority (R1 highest).

A robot stays at its goal after delivery and WMS only plans active robots, so
every goal must be unique and must not lie on a route planned later.
"""

SHELVES = [13, 19, 25, 16, 22, 28]
CHARGING_CELLS = (38, 39)

SCENARIOS = {
    "A": {
        "title": "ICA separates two robots in the two-lane aisle",
        "shelves": SHELVES,
        "robots": [("R1", 0, 20), ("R2", 32, 20), ("R3", 36, 6), ("R4", 41, 20)],
        "tasks": [("T1", 2, 20), ("T2", 26, 9), ("T3", 29, 4), ("T4", 31, 1)],
    },
    "B": {
        "title": "Head-on in row 5 that only runtime avoidance can resolve",
        "shelves": SHELVES,
        "robots": [("R1", 30, 12), ("R2", 35, 12), ("R3", 0, 10), ("R4", 5, 10)],
        "tasks": [("T1", 31, 34), ("T2", 34, 30), ("T3", 1, 12), ("T4", 4, 17)],
    },
    "C": {
        "title": "Head-on in the left single-lane aisle where Bug2 detours too far",
        "shelves": SHELVES,
        "robots": [("R1", 0, 30), ("R2", 31, 30), ("R3", 5, 20), ("R4", 41, 20)],
        "tasks": [("T1", 2, 12), ("T2", 18, 1), ("T3", 10, 21), ("T4", 40, 29)],
    },
    "D": {
        "title": "Battery overconsumption after pickup triggers joint ICA replanning",
        "shelves": SHELVES,
        "robots": [("R1", 32, 6), ("R2", 0, 12), ("R3", 5, 12), ("R4", 41, 12)],
        "battery_capacity": 12,
        "tasks": [("T1", 26, 2), ("T2", 1, 35), ("T3", 4, 17), ("T4", 40, 29)],
        # Replace random jumps with a repeatable extra drain on R1's first move.
        "extra_drain": {"R1": {1: 2}},
    },
}

DEFAULT_SCENARIO = "A"
