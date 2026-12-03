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
  # decoded from drives: range against a stationary target, wheel speeds and the camera's lead, lateral against
  # openpilot's vision lead. 32 tracks at 20 Hz, an empty track is all zeros.
  for a in range(0x3A5, 0x3A5 + 32):
    parts.append(f"""
BO_ {a} RADAR_TRACK_{a:x}: 24 RADAR
 SG_ CHECKSUM : 0|16@1+ (1,0) [0|65535] "" XXX
 SG_ COUNTER : 16|8@1+ (1,0) [0|255] "" XXX
 SG_ STATE : 32|8@1+ (1,0) [0|255] "" XXX
 SG_ AGE : 40|8@1+ (1,0) [0|255] "" XXX
 SG_ UNKNOWN_1 : 48|8@1+ (1,0) [0|255] "" XXX
 SG_ LONG_DIST : 63|13@1+ (0.05,0) [0|409.55] "m" XXX
 SG_ LAT_DIST : 76|12@1- (0.05,0) [-102.4|102.35] "m" XXX
 SG_ REL_SPEED : 88|14@1- (0.01,0) [-81.92|81.91] "m/s" XXX
    """)

  return {"hyundai_canfd_radar.dbc": "".join(parts)}
