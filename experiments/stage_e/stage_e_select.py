"""Select the confirmation comparator from the predeclared refinement rule."""
import csv
from pathlib import Path

ROOT = Path("results/stage_e")


def select():
    with (ROOT / "refinement_gates.csv").open(newline="") as stream:
        gates = list(csv.DictReader(stream))
    matched = [r for r in gates if r["Candidate"]=="DOBSlow"
               and r["Assessment"]=="MatchedNonInferiority"]
    strong = [r for r in gates if r["Candidate"]=="DOBSlow"
              and r["Profile"]=="FaultActuator" and r["Assessment"]=="FaultTrackingBenefit"]
    assert len(matched)==6 and len(strong)==1
    checks = matched+strong
    assert all(r["N"]==r["Scheduled"]=="6" for r in checks)
    eligible = all(r["Result"]=="Pass" for r in checks)
    choice = 2/3 if eligible else .35
    description = "slower_passed_all_selection_gates" if eligible else "primary_replication_after_slower_rejected"
    selected = f"TimeConstant_s,Reason\n{choice},{description}\n"
    path = ROOT/"selection.csv"
    if path.exists():
        assert path.read_text()==selected
    else:
        assert not any((ROOT/"confirmation").glob("*.csv"))
        path.write_text(selected)
    print(selected, end="")


if __name__ == "__main__":
    select()
