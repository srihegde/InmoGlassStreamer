"""Limits on how far a calibration can be trusted, shared by charuco.py (which needs OpenCV) and
calibrate.py's combine (which doesn't, so it can't import charuco)."""

# A focal length whose standard deviation is over this share of it is flagged.
MAX_FOCAL_STD_SHARE = 0.01

# The k3 reason calibrate.py records when k3 was held at 0 because --fix-k3 asked for it, not for a gap.
K3_ASKED = "asked for"
