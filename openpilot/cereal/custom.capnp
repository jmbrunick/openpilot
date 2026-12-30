using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

# NAP live OSM speed-limit sample. SI units. Published by selfdrive.mapd.
struct LiveMapDataNAP @0x81c2f05a394cf4af {
  speedLimit @0 :Float32;            # m/s, 0 if unknown
  speedLimitValid @1 :Bool;
  nextSpeedLimit @2 :Float32;        # m/s, 0 if unknown
  nextSpeedLimitDistance @3 :Float32; # m
  latitude @4 :Float64;
  longitude @5 :Float64;
  bearingDeg @6 :Float32;
  roadName @7 :Text;
  highway @8 :Text;
  wayId @9 :UInt64;
  source @10 :Text;                  # "sign" | "tesla" | "tesla_learned" | "osm" | "osm_default"
  dbLoaded @11 :Bool;
  matchDistance @12 :Float32;        # m, distance to matched way
  onRoundabout @13 :Bool;
  approachingRoundabout @14 :Bool;
  roundaboutDistance @15 :Float32;   # m to circulating way; 0 if on
  roundaboutSpeedLimit @16 :Float32; # m/s, OSM maxspeed on the RB way
  roundaboutWayId @17 :UInt64;
  # Tesla Pre-AP map limit (NAPTeslaLimitEnable or NAPTeslaLimitPrimary). CAN bus 0. Raw values:
  # speedLimit / source carry the Tesla-first choice; these stay the plain debounced reads.
  teslaBaseMph @18 :Int16;           # 0x238 mux 3 base map limit, debounced (3 s, conf >= 90); 0 = unknown
  teslaMppMph @19 :Int16;            # 0x2F8 MPP limit, display only, never confirms; 0 = unknown
  teslaConf @20 :Int16;              # 0x238 UI_splineLocConfidence (latest)
  teslaValid @21 :Bool;              # teslaBaseMph is debounced and fresh
  osmRawMph @22 :Int16;              # tagged OSM limit before any sign override; 0 = unknown / estimated
  autoConfirmSeq @23 :UInt32;        # +1 per auto-confirmed sign override mapd stored
  reviewFlag @24 :Bool;              # true only on the tick a review flag line was written
  reviewReason @25 :Text;            # reason of that flag ("" otherwise)
  # Speed-sign Temp (mapd/temp_limit.py): this drive only, never saved.
  # While tempActive, speedLimit = tempMph and source = "temp".
  tempActive @26 :Bool;
  tempMph @27 :Int16;
  tempEndReason @28 :Text;           # why the last Temp ended: sign / map / road / clear ("" = none yet)
  tempEndSeq @29 :UInt32;            # +1 each time a Temp ends (UI shows the reason briefly)
  tempNoCueM @30 :Float32;           # m driven since the last construction cue (ends at 5000)
}

# NAP on-drive MUTCD camera speed-sign sample. Display/log only. mph in the field name.
struct LiveSpeedSignNAP @0xaedffd8f31e7b55d {
  mph @0 :Int16;          # posted mph, 0 if none
  conf @1 :Float32;
  valid @2 :Bool;         # live detection including HUD hold
  weightsMissing @3 :Bool; # ONNX failed to load; HUD shows NO WT, never a fake mph
  detectPaused @4 :Bool;   # HUD WAIT if set. Engaged detect leaves this false.
  # Where the last confirmed sign stands (GPS at the photo + box geometry).
  # Log only; signSeq increments per new placement, 0 = none yet.
  signSeq @5 :UInt32;
  signLat @6 :Float64;
  signLon @7 :Float64;
  signHeading @8 :Float32;  # deg, vehicle GPS bearing at the photo
  signSigmaM @9 :Float32;   # 1-sigma position uncertainty, m
  signRangeM @10 :Float32;  # forward range at the read, m
  signPx @11 :Float32;      # read box height, px
  signMph @12 :Int16;
  # v2.3 confirm prompt. mph above is the last Yes-confirmed plate; an agreed
  # read only proposes. The plate changes when the driver taps Yes.
  proposedMph @13 :Int16;      # 0 = no prompt
  proposedConf @14 :Float32;
  proposedSeq @15 :UInt32;
  proposedWayId @16 :UInt64;   # mapd way matched when the sign was READ
  proposedHeading @17 :Float32; # GPS bearing at the read, deg
  proposedLat @18 :Float64;    # car GPS at the read
  proposedLon @19 :Float64;
}

# NAP radar cone-line sample. Log only. Does not steer.
# lat*, wouldLimit, and wouldSteer are path-relative device y, +right
# (modelV2.position.y and PathObstacle y). radarState.yRel is +left;
# device y = -yRel. side is the real side of the lane and therefore
# has the opposite sign from lat: +1 left, -1 right.
# wouldSteer is the shift away from the line, capped at 0.4 m, for
# later evaluation. controlsd does not apply it.
struct ConeLineNAP @0xf35cc4560bbf6ec2 {
  active @0 :Bool;
  side @1 :Int8;             # +1 left of the path, -1 right, 0 none
  confidence @2 :Float32;
  count @3 :UInt8;
  latNear @4 :Float32;       # path-relative y at ~15 m, +right
  latMid @5 :Float32;        # ~30 m, +right
  latFar @6 :Float32;        # ~45 m, +right
  wouldLimit @7 :Float32;    # m, +right; shift that would leave ~1 m of clearance
  barrier @8 :Bool;          # continuous guardrail / barrier, not a cone line
  parked @9 :Bool;           # short wide cluster rejected as a parked car
  spanM @10 :Float32;
  wouldSteer @11 :Float32;   # m, +right; in-lane cone shift (corridor midpoint / away from one line), |v| <= 1.0
  # Oct 14 corridor: both sides tracked at once.
  leftActive @12 :Bool;
  leftClear @13 :Float32;    # m from path centre to the nearest left post, 0 when none
  rightActive @14 :Bool;
  rightClear @15 :Float32;   # m from path centre to the nearest right post, 0 when none
  corridor @16 :Bool;        # both sides active; wouldSteer aims at the midpoint
  marginM @17 :Float32;      # smallest clearance to a tracked line after wouldSteer
  releasing @18 :Bool;       # corridor ended; wouldSteer easing to 0 (applied while easing)
}

# NAP in-path / roadside obstacle sample. Log only, plus an animal/person
# chime. y is path-relative, +right (device frame; radarState.yRel is +left
# and y = -yRel). Vision fields are NaN until a radar trigger asks for a
# patch. brakeGate is a future hook and is not applied.
struct PathObstacleNAP @0xda96579883444c35 {
  active @0 :Bool;
  trackId @1 :UInt64;
  range @2 :Float32;             # m, camera frame
  lateral @3 :Float32;           # m, path-relative, +right
  vRel @4 :Float32;              # m/s, radar longitudinal relative
  vLat @5 :Float32;              # m/s, +right
  radarConf @6 :Float32;         # 0..1
  visionConf @7 :Float32;        # 0..1, NaN if not evaluated
  visionEvaluated @8 :Bool;
  lightingScore @9 :Float32;     # 0 poor .. 1 good
  wRadar @10 :Float32;
  wVision @11 :Float32;
  fusedScore @12 :Float32;
  agree @13 :Bool;               # both confidences over their bars
  rejectReason @14 :Text;
  inPath @15 :Bool;
  timeToReach @16 :Float32;      # s, NaN if not closing
  objectClass @17 :ObjectClass;
  visionConfHuman @18 :Float32;
  visionConfAnimal @19 :Float32;
  visionConfObstacle @20 :Float32;
  clusterCount @21 :UInt8;
  spanM @22 :Float32;            # lateral span of the cluster, m
  timeToEnter @23 :Float32;      # s, 0 if already in the path
  entering @24 :Bool;
  zone @25 :Zone;
  brakeGate @26 :Bool;           # log-only: agree + in path or entering, any class
  chimed @27 :Bool;
  chimeReason @28 :Text;
  scanUs @29 :Float32;
  visionUs @30 :Float32;
  livelyScore @31 :Float32;     # 0 still .. 1 moved in the last ~2 s
  # Radar-stage fields forwarded to the camera helper. Additive.
  y @32 :Float32;                # device frame, +right
  along @33 :Float32;            # m/s ground speed along the road
  radarClass @34 :ObjectClass;
  memberIds @35 :List(UInt64);
  laneProbMin @36 :Float32;      # min(left, right) lane prob, for lighting
  pathYStd3s @37 :Float32;       # model y std near t=3 s
  overBudget @38 :Bool;
  heartbeat @39 :Bool;
  # Night drive-over. Radard sets modelLeadAgree when a model or radar
  # lead sits on this stationary in-lane return. driveOverReason is the
  # chime-side suppression (light, no_solid, beyond_60) and is empty
  # until the camera helper decides. Daytime lead matches stay quiet.
  modelLeadAgree @40 :Bool;
  driveOverReason @41 :Text;

  enum ObjectClass {
    unknown @0;
    human @1;
    animal @2;
    obstacle @3;
  }

  enum Zone {
    none @0;
    inPath @1;
    entering @2;
    roadside @3;
  }
}

# Camera-helper result. Same type id as the old empty CustomReserved4.
# The chime reads this. radard does not.
struct PathObstacleVisionNAP @0x80ae746ee2596b11 {
  trackId @0 :UInt64;
  visionEvaluated @1 :Bool;
  visionConf @2 :Float32;
  visionConfHuman @3 :Float32;
  visionConfAnimal @4 :Float32;
  visionConfObstacle @5 :Float32;
  lightingScore @6 :Float32;
  wRadar @7 :Float32;
  wVision @8 :Float32;
  fusedScore @9 :Float32;
  agree @10 :Bool;
  objectClass @11 :PathObstacleNAP.ObjectClass;
  zone @12 :PathObstacleNAP.Zone;
  brakeGate @13 :Bool;
  chimed @14 :Bool;
  chimeReason @15 :Text;
  livelyScore @16 :Float32;
  visionUs @17 :Float32;
  # Set when this attempt produced no score. Empty when a score was written.
  # no_connection, no_frame, stale_frame, roi_out_of_frame, budget, model_error.
  visionFailReason @18 :Text;
  # Night drive-over suppression. Empty when the rule did not suppress.
  # light: crop is headlights or taillights. no_solid: nothing solid in
  # the crop and no model lead. beyond_60: farther than low-beam range.
  driveOverReason @19 :Text;
  # Oct 14 path-object response: geometry of the same track, so consumers
  # (controlsd avoid, planner brake log) need only this vision-confirmed message.
  rangeM @20 :Float32;       # m, camera frame
  lateral @21 :Float32;      # m, path-relative centre, +right
  spanM @22 :Float32;        # m, lateral span of the cluster
  vRel @23 :Float32;         # m/s, radar longitudinal relative
}

# NAP other-sign reader (NAPSignOthers). Display / log only: nothing here
# feeds planning or longitudinal control. Stop confirmations are cross-checked
# against the driving model's own stop plan (modelV2 velocity), never sent on.
struct OtherSignsNAP @0xa5cd762cd951a455 {
  enabled @0 :Bool;          # NAPSignOthers on
  readerMissing @1 :Bool;    # no other_signs.onnx installed; family reads are no-ops
  family @2 :Text;           # stop, yield, do_not_enter, school, railroad, curve, or ""
  conf @3 :Float32;
  trackId @4 :UInt32;
  hud @5 :Bool;              # passes the per-family HUD rule
  confirmed @6 :Bool;        # passes the per-family confirmation (log) rule
  reads @7 :UInt8;           # agreeing reads on this track
  modelStopPlan @8 :Bool;    # modelV2 plan slows to a stop (stop cross-check)
  detail @9 :Text;           # e.g. curve direction "left"/"right"
}

# NAP stoplight-green chime (selfdrive/stoplightd). Camera only, never
# brakes, steers, or changes engagement. Published at ~4 Hz while stopped
# in Drive, 1 Hz otherwise. soundd plays the ding on chime; the HUD shows
# the red flag and a short green flash. Same type id as the old empty
# CustomReserved6.
struct StoplightNAP @0xf98d843bfd7004a3 {
  enabled @0 :Bool;          # NAPStoplightChime
  gated @1 :Bool;            # stopped in Drive; the camera is only read while true
  redLight @2 :Bool;         # a confirmed red signal lamp is lit ahead
  green @3 :Bool;            # red -> green seen at this stop (cleared when the car moves)
  chime @4 :Bool;            # true on the one message where the ding fires
  chimeCount @5 :UInt32;     # +1 per ding this drive
  redCount @6 :UInt8;        # red lamps that passed the lamp test this frame
  greenCount @7 :UInt8;
  redX @8 :Float32;          # full-res px of the lit red (-1 when none)
  redY @9 :Float32;
  reason @10 :Text;          # chime pairing, e.g. "red(1406,233)->green(1404,306)"
  frameReason @11 :Text;     # "" when a frame was scored; no_connection / no_frame / stale_frame / budget
  scanMs @12 :Float32;       # detector time for this frame
  speed @13 :Float32;        # m/s, livePose speed the gate used
  laneRed @14 :Bool;         # own-lane red head tracked for cautious no-lead auto-resume
  laneGreen @15 :Bool;       # own-lane confirmed red -> green (never set by ding fallback)
  laneIntent @16 :Text;      # blinker intent used: off / left / right / hazard
  laneShape @17 :Text;       # confirmed green shape: round / left / right / unknown
  laneReason @18 :Text;      # compact lane-green decision reason
  hudOwnHead @19 :Bool;      # true when HUD should show lane-specific hudRed/hudGreen
  hudRed @20 :Bool;          # lane-specific red flag for HUD (redLight stays tracker-raw)
  hudGreen @21 :Bool;        # lane-specific green flag for HUD (green stays tracker-raw)
}

struct CustomReserved7 @0xb86e6369214c01c8 {
}

# NAP stop verification (selfdrive/nap_stopverify). Camera check on demand:
# published at ~5 Hz only while the model-speed blend has a stop request up
# (longitudinalPlan.napStopVerifyReq), plus one inactive message when it drops.
# It only reports; the planner decides. Same type id as the old empty
# CustomReserved8.
struct StopVerifyNAP @0xf416ec09499d9d19 {
  reqId @0 :UInt32;          # the request this answers (0: no request)
  active @1 :Bool;
  light @2 :UInt8;           # head over the planned path, confirmed: 0 none, 1 green, 2 yellow, 3 red
  lightStreak @3 :UInt8;     # consecutive frames of the current colour
  lightDistM @4 :Float32;    # m, head distance (height estimate), -1 none
  lightLateralM @5 :Float32; # m, head lateral from the path, + right
  lightConf @6 :Float32;     # 0..1 heuristic
  greenSeen @7 :Bool;        # a confirmed green during this request
  redSeen @8 :Bool;
  yellowSeen @9 :Bool;
  stopSign @10 :Bool;        # a confirmed stop sign: the camera octagon finder (nap_stopsign) or otherSignsNAP
  stopSignConf @11 :Float32;
  signReader @12 :Bool;      # the other-sign reader is installed and on
  frames @13 :UInt16;        # frames checked for this request
  scanMs @14 :Float32;
  frameReason @15 :Text;     # why no frame was checked ("" when one was)
  nRed @16 :UInt8;           # heads of each colour in the path region this frame
  nYellow @17 :UInt8;
  nGreen @18 :UInt8;
  stopSignDistM @19 :Float32;  # m, camera stop sign distance (size estimate), -1 none
  stopSignSource @20 :UInt8;   # 0 none, 1 camera (nap_stopsign), 2 otherSignsNAP reader
  stopSignHits @21 :UInt8;     # camera hits in the last 4 scans
}

struct CustomReserved9 @0xa1680744031fdb2d {
}

# NAP stop-sign map (stopmapd, Experimental Mode): the nearest stop line ahead that
# applies to the car's approach, from the OSM seed or learned stops.
struct StopMapNAP @0xcb9fd56c7057593a {
  active @0 :Bool;            # a stop applies ahead within range
  distM @1 :Float32;          # m along the heading to the stop line, -1 none
  source @2 :UInt8;           # 0 none, 1 OSM seed, 2 learned (day camera), 3 learned (model stops, 2+ drives)
  flags @3 :UInt8;            # seed flags: 1 all-way, 2 node on the junction, 4 direction resolved
  trust @4 :UInt8;            # 1: may start the regen approach before the model's own stop intent
  lateralM @5 :Float32;       # m, line offset from the straight line ahead (+ right)
  bearingDiffDeg @6 :Float32; # deg between the approach and the car's heading
  gpsOk @7 :Bool;
  seedCount @8 :UInt32;       # seed approaches loaded (the state files around the car)
  learnedCount @9 :UInt16;
  learnedActive @10 :UInt16;
  signalActive @11 :Bool;     # a mapped traffic signal applies ahead within range
  signalDistM @12 :Float32;   # m along heading to the signal stop line, -1 none
  signalFlags @13 :UInt8;     # tile flags for the signal
  signalLateralM @14 :Float32; # m lateral offset (+ right)
}

struct CustomReserved11 @0xc2243c65e0340384 {
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct CustomReserved13 @0xcd96dafb67a082d0 {
}

struct CustomReserved14 @0xb057204d7deadf3f {
}

struct CustomReserved15 @0xbd443b539493bc68 {
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct CustomReserved17 @0xa30662f84033036c {
}

struct CustomReserved18 @0xc86a3d38d13eb3ef {
}

struct CustomReserved19 @0xa4f1eb3323f5f582 {
}
