import json
import os
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.nap.speed_sign_digit import digit_reader as dr
from openpilot.selfdrive.speedsignd.detect_types import SpeedSign


def _logits(seq: str, t: int = 12, hi: float = 8.0) -> np.ndarray:
  """T x 11 logits whose greedy CTC path spells `seq` (blank between repeats)."""
  path = []
  for i, ch in enumerate(seq):
    if i and seq[i - 1] == ch:
      path.append(dr.BLANK)
    path.append(dr.VOCAB.index(ch))
  path += [dr.BLANK] * (t - len(path))
  x = np.zeros((t, 11), np.float32)
  for i, c in enumerate(path):
    x[i, c] = hi
  return x


# ---- crop / preprocess
def test_crop_shape_and_margin():
  g = np.zeros((200, 200), np.uint8)
  g[50:150, 60:140] = 255
  c = dr.crop_plate(g, (60, 50, 80, 100))
  assert c.shape == (dr.IH, dr.IW) and c.dtype == np.uint8
  assert c[dr.IH // 2, dr.IW // 2] == 255
  assert c[0, 0] < 128   # 8% margin shows the dark surround


def test_crop_out_of_bounds_replicates_and_bad_boxes():
  g = np.full((40, 40), 77, np.uint8)
  assert dr.crop_plate(g, (-30, -30, 50, 60)).shape == (dr.IH, dr.IW)
  assert dr.crop_plate(g, (0, 0, 1, 1)) is None
  assert dr.crop_plate(None, (0, 0, 10, 10)) is None


def test_preprocess_normalizes():
  x = dr.preprocess(np.random.default_rng(0).integers(0, 255, (dr.IH, dr.IW)).astype(np.uint8))
  assert x.shape == (1, 1, dr.IH, dr.IW) and x.dtype == np.float32
  assert abs(float(x.mean())) < 1e-3


# ---- CTC decode + valid filter
def test_ctc_decode_and_repeats():
  assert dr.ctc_decode(_logits("55"))[0] == "55"
  assert dr.ctc_decode(_logits("60"))[0] == "60"
  s, conf = dr.ctc_decode(_logits("45"))
  assert s == "45" and 0.9 < conf <= 1.0
  flat = np.zeros((12, 11), np.float32)
  assert dr.ctc_decode(flat)[1] < 1e-6


@pytest.mark.parametrize("s,exp", [("25", 25), ("85", 85), ("10", 10), ("5", None), ("52", None), ("90", None),
                                    ("100", None), ("", None), ("05", None)])
def test_valid_limit_multiple_of_5(s, exp):
  assert dr.valid_limit(s) == exp


# ---- agree@0.5
def test_fuse_agree_veto_abstain():
  assert dr.fuse(50, 50, 0.9) == (True, "agree")
  assert dr.fuse(60, 50, 0.9) == (False, "veto")
  assert dr.fuse(50, 50, 0.49) == (None, "abstain")
  assert dr.fuse(50, None, 0.99) == (None, "abstain")
  assert dr.fuse(None, 50, 0.99) == (None, "abstain")


# ---- default off / missing model
def test_default_off_returns_none(tmp_path):
  rd = dr.DigitReader(path=str(tmp_path / "nope.onnx"), log_path=str(tmp_path / "p.jsonl"))
  assert rd.enabled is False
  assert rd.read_top(np.zeros((100, 100), np.uint8), [SpeedSign(50, 0.9, (10, 10, 40, 50))]) is None
  assert rd.on_prompt(SimpleNamespace(mph=50, conf=0.9, seq=1), 3) is None
  assert not os.path.exists(tmp_path / "p.jsonl")


def test_missing_model_never_raises(tmp_path):
  rd = dr.DigitReader(path=str(tmp_path / "nope.onnx"), log_path=str(tmp_path / "p.jsonl"))
  rd.set_enabled(True)
  assert not rd.ok and rd.error == "missing"
  f = rd.read_top(np.zeros((100, 100), np.uint8), [SpeedSign(50, 0.9, (10, 10, 40, 50))])
  assert f["digit_mph"] is None and f["fusion"] == "no_model" and f["digit_agree"] is None
  assert rd.read_top(None, []) is None   # no YOLO hit -> no read
  assert dr.jsonl_fields(None) == {}


def test_corrupt_model_never_raises(tmp_path):
  p = tmp_path / "bad.onnx"
  p.write_bytes(b"not an onnx")
  rd = dr.DigitReader(path=str(p))
  rd.set_enabled(True)
  assert not rd.ok and rd.error


class _FakeSession:
  def __init__(self, seq):
    self.seq = seq
    self.inputs = []

  def run(self, _out, feed):
    self.inputs.append(next(iter(feed.values())))
    return [_logits(self.seq)[None]]


def test_read_top_uses_top_hit_and_crop_offset(tmp_path):
  rd = dr.DigitReader(path=str(tmp_path / "x.onnx"), log_path=str(tmp_path / "p.jsonl"))
  rd.enabled, rd.session, rd._inp = True, _FakeSession("50"), "x"
  y = np.zeros((120, 120), np.uint8)
  nv = SimpleNamespace(y=y, crop=(1000, 500, 120, 120))
  signs = [SpeedSign(60, 0.5, (1010, 510, 30, 40)), SpeedSign(50, 0.8, (1040, 520, 40, 50))]
  f = rd.read_top(nv, signs)
  assert f["digit_mph"] == 50 and f["digit_agree"] is True and f["fusion"] == "agree" and f["digit_ms"] >= 0
  assert rd.session.inputs[0].shape == (1, 1, dr.IH, dr.IW)
  assert rd.take_last() == f and rd.take_last() is None
  # disagreement with the YOLO class mph -> veto (logged only)
  rd.session = _FakeSession("60")
  assert rd.read_top(nv, [SpeedSign(50, 0.8, (1040, 520, 40, 50))])["fusion"] == "veto"


def test_prompt_fields_and_prompts_jsonl_row(tmp_path):
  log = tmp_path / "prompts.jsonl"
  rd = dr.DigitReader(path=str(tmp_path / "x.onnx"), log_path=str(log))
  rd.enabled, rd.session = True, object()
  rd.on_read(7, {"digit_mph": 50, "digit_conf": 0.9, "digit_agree": True, "fusion": "agree"})
  rd.on_read(7, {"digit_mph": 50, "digit_conf": 0.7, "digit_agree": True, "fusion": "agree"})
  p = SimpleNamespace(mph=50, conf=0.88, seq=4)
  f = rd.on_prompt(p, 7)
  assert f == {"digit_mph": 50, "digit_conf": 0.9, "digit_agree": True, "fusion": "agree", "digit_reads": 2}
  assert p.digit_agree is True and p.digit_mph == 50 and p.mph == 50   # prompt mph untouched
  row = json.loads(log.read_text().splitlines()[0])
  assert row["kind"] == "digit_shadow" and row["seq"] == 4 and row["fusion"] == "agree"
  rd.on_read(8, {"digit_mph": 60, "digit_conf": 0.9, "digit_agree": False, "fusion": "veto"})
  assert rd.prompt_fields(8, 50)["digit_agree"] is False
  assert rd.prompt_fields(99, 50)["fusion"] == "abstain"


def test_jsonl_line_carries_digit_fields_only_when_present():
  from openpilot.selfdrive.speedsignd.jsonl import make_record, record_line
  rec = make_record(1.0, 45.0, -95.0, 90.0, 50, 0.9)
  assert "digit" not in record_line(rec)
  rec.update(dr.jsonl_fields({"digit_mph": 50, "digit_conf": 0.91, "digit_agree": True, "fusion": "agree", "digit_ms": 3.0}))
  line = json.loads(record_line(rec))
  assert line["digit_mph"] == 50 and line["digit_agree"] is True and line["fusion"] == "agree" and "digit_ms" not in line


def test_timing_line_digit_ms():
  from openpilot.selfdrive.speedsignd.speedsignd import format_read_timing
  kw = {"read_interval_ms": 1000, "infer_ms": 12, "engaged": True, "backoff": False, "reason": "pace"}
  assert "digit_ms" not in format_read_timing(**kw)
  assert format_read_timing(**kw, digit_ms=4.25).endswith(" digit_ms=4.2")


def test_param_default_off():
  from openpilot.selfdrive.speedsignd.speedsignd import read_digit_param

  class P:
    def get_bool(self, k):
      raise KeyError(k)
  assert read_digit_param(P()) is False
  assert read_digit_param(SimpleNamespace(get_bool=lambda k: k == dr.PARAM)) is True
  here = os.path.dirname(os.path.abspath(__file__))
  keys = open(os.path.join(here, "../../../../common/nap_params_keys.h")).read()
  assert '{"NAPSignDigitReader", {PERSISTENT, BOOL, "0"}}' in keys


def test_onnx_smoke(tmp_path):
  """Real onnxruntime session on a tiny stand-in model with the shipped I/O contract: x[1,1,64,48] -> logits[1,12,11]."""
  ort = pytest.importorskip("onnxruntime")
  onnx = pytest.importorskip("onnx")
  TensorProto, helper, numpy_helper = onnx.TensorProto, onnx.helper, onnx.numpy_helper
  const = numpy_helper.from_array(_logits("35")[None].astype(np.float32), "c")
  zero = numpy_helper.from_array(np.zeros((1,), np.float32), "z")
  g = helper.make_graph(
    [helper.make_node("ReduceMean", ["x"], ["m"], keepdims=0), helper.make_node("Mul", ["m", "z"], ["mz"]),
     helper.make_node("Add", ["c", "mz"], ["logits"])],
    "digit_stub", [helper.make_tensor_value_info("x", TensorProto.FLOAT, [1, 1, 64, 48])],
    [helper.make_tensor_value_info("logits", TensorProto.FLOAT, [1, 12, 11])], [const, zero])
  m = helper.make_model(g, opset_imports=[helper.make_opsetid("", 12)])
  m.ir_version = 7
  p = tmp_path / "digit_crnn.onnx"
  onnx.save(m, str(p))
  assert ort is not None
  rd = dr.DigitReader(path=str(p), log_path=str(tmp_path / "p.jsonl"))
  rd.set_enabled(True)
  assert rd.ok, rd.error
  f = rd.read_top(np.full((80, 80), 128, np.uint8), [SpeedSign(35, 0.7, (10, 10, 40, 55))])
  assert f["digit_mph"] == 35 and f["fusion"] == "agree"


def test_real_model_if_present():
  """Optional: the trained weights (not in git). NAP_DIGIT_ONNX=/path/digit_crnn_full_v1.onnx to run."""
  pytest.importorskip("onnxruntime")
  p = os.environ.get(dr.ONNX_ENV)
  if not p or not os.path.isfile(p):
    pytest.skip("trained digit_crnn.onnx not present")
  rd = dr.DigitReader(path=p)
  rd.set_enabled(True)
  assert rd.ok
  sess_out = rd.session.run(None, {rd._inp: dr.preprocess(np.zeros((dr.IH, dr.IW), np.uint8))})[0]
  assert np.asarray(sess_out).shape == (1, 12, 11)
