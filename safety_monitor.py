



def monitor_safety(robot_states, routes, warehouse_map, bug_2_threshold = 10):
    report = {
        "replan_required":False,
        "route_conflict":False,
        "deviations": False,
        "safe": True,
        "reason": None
    }

    

    # Unsafe Scenarios
    # 1: Bug2 Takes to long for one of the robots

    for id, robot in robot_states.items():
        if robot["currentbug2steps"] >= bug_2_threshold: 
            print("\tBUG2 TIMEOUT")
            report["replan_required"] = True
            report["safe"] = False
            report["reason"] = "Bug2TimeOut"

            return report
    # 2. deadlock  = all are waiting
    deadlock = True
    for id, robot in robot_states.items():
        if not robot["waiting"]: 
            deadlock = False

    if deadlock:
        print("\tDEADLOCK")
        report["replan_required"] = True
        report["safe"] = False
        report["reason"] = "Deadlock"

    return report
