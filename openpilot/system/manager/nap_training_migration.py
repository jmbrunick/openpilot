"""Training guide carry-over for the rebased fork.

Upstream bumps training_version when it adds guide pages (0.11.3 went from
"0.2.0" to "2"). hardwared will not start the car until CompletedTrainingVersion
equals it, and Settings > Device > Review Training Guide never writes the param.
A driver who finished any earlier guide on nap-alpha would be stuck offroad, so
carry that completion over to the current version once, at manager start.
"""
from openpilot.common.version import training_version

PARAM_TRAINING = "CompletedTrainingVersion"


def migrate_training_version(params) -> bool:
  """Mark the current guide complete if any earlier one was. Returns True if it wrote."""
  done = params.get(PARAM_TRAINING)
  if isinstance(done, bytes):
    done = done.decode("utf-8", "ignore")
  if done in (None, "", "0") or done == training_version:
    return False
  params.put(PARAM_TRAINING, training_version, block=True)
  return True
