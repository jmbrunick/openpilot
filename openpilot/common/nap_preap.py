"""Pre-AP Model S detection shared by modeld and controlsd."""


def is_preap_car(CP) -> bool:
  return getattr(CP, "brand", "") == "tesla" and getattr(CP, "carFingerprint", "") == "TESLA_MODEL_S_PREAP"
