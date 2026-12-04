#!/usr/bin/env python3


def generate():
  parts = []
  parts.append("""
VERSION ""


NS_ :
    NS_DESC_
    CM_
    BA_DEF_
    BA_
    VAL_
    CAT_DEF_
    CAT_
    FILTER
    BA_DEF_DEF_
    EV_DATA_
    ENVVAR_DATA_
    SGTYPE_
    SGTYPE_VAL_
    BA_DEF_SGTYPE_
    BA_SGTYPE_
    SIG_TYPE_REF_
    VAL_TABLE_
    SIG_GROUP_
    SIG_VALTYPE_
    SIGTYPE_VALTYPE_
    BO_TX_BU_
    BA_DEF_REL_
    BA_REL_
    BA_DEF_DEF_REL_
    BU_SG_REL_
    BU_EV_REL_
    BU_BO_REL_
    SG_MUL_VAL_

BS_:

BU_: XXX
    """)

  # Front radar object list on CAN FD platforms with a camera-SCC front camera (e.g. 2025 Kia Carnival HDA I),
  # decoded from 130 min of drives (2.26M track samples). 32 tracks at 20 Hz. An empty track has LONG_DIST 0.
  #   LONG_DIST      checked against a stationary target, the wheel speeds and the camera's lead
  #   LAT_DIST       left positive, checked against openpilot's vision lead
  #   REL_SPEED      fixed objects close at the car's speed, matches the camera's lead
  #   TRACK_STATUS   1 new, 2 tentative, 3 confirmed and measured, 4 confirmed and coasting (COAST_COUNT > 0),
  #                  7 tentative and coasting. 0 only on a placeholder at the maximum range, for one frame.
  #   COAST_COUNT    radar scans without a measurement, back to 0 when the track is measured again
  #   STATUS_COARSE  1 for TRACK_STATUS 1/2/7, 2 for 3, 3 for 4 (no exception in 2.26M samples)
  #   MOTION_CLASS   0 not classified, 1 stationary, 2 moving. Set about 0.5 s after a track appears, on confirmed tracks
  #                  (99.9%). 2 is kept when the object stops (2 -> 1 seen 3 times in 240k samples), 1 becomes 2 when a
  #                  standing object moves off, at about 3 m/s. Confirmed tracks with AGE over 30 while driving: 98.4% of
  #                  objects moving our way are 2, 97.3% of fixed objects are 1, oncoming traffic is 0 (75%) or 1.
  #   AGE            radar scans (about 14 per second) since the track started, stops at 255. It restarts when the radar
  #                  reuses the slot for another object.
  #   SCAN           2 bit counter, the same in all 32 tracks, steps every other frame
  #   LAT_SPEED      its sum over 2 s matches the change of LAT_DIST (r = 0.90, slope 0.97)
  #   REL_ACCEL      relative acceleration: its sum over 1 s follows the change of REL_SPEED (r = 0.78, same sign 97%).
  #                  The scale is not settled, between 0.035 and 0.05 per bit.
  # Not decoded, the names only mark the bit ranges: UNKNOWN_32, FLAG_37, FLAG_38, UNKNOWN_56, FLAG_102, FLAG_103,
  # UNKNOWN_130. FLAG_38 and FLAG_103 are mostly set on tracks near the camera's lead, at most 5 and 11 tracks per frame.
  # Never set: bits 26, 29, 39, 55, 117, 128, 129. Bytes 17-23 are constant.
  for a in range(0x3A5, 0x3A5 + 32):
    parts.append(f"""
BO_ {a} RADAR_TRACK_{a:x}: 24 RADAR
 SG_ CHECKSUM : 0|16@1+ (1,0) [0|65535] "" XXX
 SG_ COUNTER : 16|8@1+ (1,0) [0|255] "" XXX
 SG_ STATUS_COARSE : 24|2@1+ (1,0) [0|3] "" XXX
 SG_ MOTION_CLASS : 27|2@1+ (1,0) [0|3] "" XXX
 SG_ SCAN : 30|2@1+ (1,0) [0|3] "" XXX
 SG_ UNKNOWN_32 : 32|5@1+ (1,0) [0|31] "" XXX
 SG_ FLAG_37 : 37|1@1+ (1,0) [0|1] "" XXX
 SG_ FLAG_38 : 38|1@1+ (1,0) [0|1] "" XXX
 SG_ AGE : 40|8@1+ (1,0) [0|255] "" XXX
 SG_ COAST_COUNT : 48|4@1+ (1,0) [0|15] "" XXX
 SG_ TRACK_STATUS : 52|3@1+ (1,0) [0|7] "" XXX
 SG_ UNKNOWN_56 : 56|7@1- (1,0) [-64|63] "" XXX
 SG_ LONG_DIST : 63|13@1+ (0.05,0) [0|409.55] "m" XXX
 SG_ LAT_DIST : 76|12@1- (0.05,0) [-102.4|102.35] "m" XXX
 SG_ REL_SPEED : 88|14@1- (0.01,0) [-81.92|81.91] "m/s" XXX
 SG_ FLAG_102 : 102|1@1+ (1,0) [0|1] "" XXX
 SG_ FLAG_103 : 103|1@1+ (1,0) [0|1] "" XXX
 SG_ LAT_SPEED : 104|13@1- (0.0125,0) [-51.2|51.1875] "m/s" XXX
 SG_ REL_ACCEL : 118|10@1- (0.05,0) [-25.6|25.55] "m/s2" XXX
 SG_ UNKNOWN_130 : 130|6@1+ (1,0) [0|63] "" XXX
    """)

  return {"hyundai_canfd_radar.dbc": "".join(parts)}
