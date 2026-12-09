"""Use the inherited physical gates as hard feasibility constraints."""

from math import isfinite


def qualified(row):
    if row["status"] != "PASS" or not row["physical_pass"] or row["analysis_error"]:
        return False
    observed = row["observed"]
    post = observed["postcapture"] if observed else None
    return bool(row["qualified_capture"] and row["qualified_hold"] and post
                and post["qualified_hold"] and post["task_time_s"] is not None
                and isfinite(post["task_time_s"])
                and len(observed["impact"]["predictions"]) > 0)


def failure_label(row):
    if qualified(row):
        return "PASS"
    return row["stop_status"] or row["status"] if not row["analysis_error"] else "ANALYSIS_OR_RUN_ERROR"
