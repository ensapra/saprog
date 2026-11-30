"""Re-target an exported policy trained with an older stance-only gait prior.

Targets are ``nominal + ACTION_SCALE*clip(action) + gait_prior(phase, command)``
and the observation never reads ``nominal``. When the older prior differs from
the current one only in its constant stance term (stance offset / push), the
difference can be folded into ``nominal`` so the runner sends exactly the
targets the network was trained with. The configuration signature is re-stamped
for the current robot; geometry/calibration changes are reported, not hidden.

Usage: python -m simulation.convert_policy SOURCE.json DEST.json
"""

import argparse
import json
from pathlib import Path

import numpy as np

from .model import configuration_signature
from .policy import GAIT_PRIOR_LIFT, GAIT_PRIOR_STRIDE, Policy, gait_prior_contract

STANCE_KEYS = ("version", "stance_offset", "stance_push")


def stance(prior):
    return (np.kron(np.full(4, float(prior["stance_offset"])), np.asarray(GAIT_PRIOR_STRIDE))
            - np.kron(np.asarray(prior["stance_push"], dtype=float), np.asarray(GAIT_PRIOR_LIFT)))


def convert(source, dest):
    doc = json.loads(Path(source).read_text(encoding="utf-8"))
    current = gait_prior_contract()
    old = doc.get("gait_prior")
    if old is None:
        raise ValueError("Policy has no gait prior; nothing to fold")
    if {k: v for k, v in old.items() if k not in STANCE_KEYS} != \
            {k: v for k, v in current.items() if k not in STANCE_KEYS}:
        raise ValueError("Gait priors differ beyond the stance term; cannot convert exactly")
    shift = stance(current) - stance(old)
    nominal = np.asarray(doc["nominal"], dtype=float) - shift
    doc["converted_from"] = {"path": str(source), "signature": doc["signature"],
                             "gait_prior": old, "nominal": doc["nominal"]}
    doc["nominal"] = nominal.tolist()
    doc["gait_prior"] = current
    doc["signature"] = configuration_signature()
    Path(dest).write_text(json.dumps(doc), encoding="utf-8")
    Policy(dest)  # Must load under the current contract.
    return shift


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("source")
    parser.add_argument("dest")
    args = parser.parse_args()
    shift = convert(args.source, args.dest)
    print(f"Wrote {args.dest}; nominal shifted by {np.round(-shift, 4).tolist()}")


if __name__ == "__main__":
    main()
