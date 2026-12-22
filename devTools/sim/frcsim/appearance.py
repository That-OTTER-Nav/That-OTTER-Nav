"""Field material appearance, calibrated on FIRST's field photo albums (2023-2026).

FIRST publishes CAD with display colors (bright alliance red/blue, aluminum drawn as matte
near-white), so the CAD's colors aren't albedos. Materials come instead from FIRST's drawings
(fieldcad.drawing_materials), and each material's albedo from the photos:

- References in the photos. Each detected AprilTag: its white margin (printed paper, 0.8) and
  black border (ink, 0.04). JPEG/phone processing adds a contrast curve; a tag's black/white ratio
  gives it as a power g of linear light (median 1.21 in 2023, 1.15 in 2025, 1.27 in 2026), and
  the panel around the tag is corrected with it. White tape (0.8) next to carpet gives the floor.
- Black HDPE: 0.057-0.071 around the 2025 reef tags, 0.05-0.08 around the 2026 tower tags.
- Natural HDPE (2026 trench): 0.44-0.69, color slightly warm.
- White panels (2023): 0.73-0.81.
- Alliance tape and paint, relative to the carpet beside it, white-balanced on the carpet:
  red ~(0.2, 0.05, 0.03), blue ~(0.03, 0.10, 0.25), each within about +-50% (tone curves differ
  per camera; the DSLR's tape/carpet ratio is ~1.7x too high, which is taken out).
- Carpet: see carpet.py.
2024's tags sit behind polycarbonate, whose glare lifts the black; its readings are not used.
Metals and polycarbonate keep physically based values (their look is mostly reflection).

Each class: (linear RGB albedo, roughness, metallic, opacity).
"""

CLASSES = {
    "aluminum": ((0.72, 0.73, 0.75), 0.4, 0.8, 1.0),
    "steel": ((0.5, 0.5, 0.52), 0.45, 0.8, 1.0),
    "polycarbonate": ((0.9, 0.92, 0.95), 0.05, 0.0, 0.25),
    "hdpe_black": ((0.06, 0.06, 0.06), 0.6, 0.0, 1.0),
    "hdpe_white": ((0.75, 0.75, 0.74), 0.55, 0.0, 1.0),
    "hdpe_natural": ((0.56, 0.53, 0.50), 0.55, 0.0, 1.0),
    "rubber": ((0.03, 0.03, 0.03), 0.8, 0.0, 1.0),
    "alliance_red": ((0.20, 0.05, 0.03), 0.5, 0.0, 1.0),
    "alliance_blue": ((0.03, 0.10, 0.25), 0.5, 0.0, 1.0),
    "black_plastic": ((0.04, 0.04, 0.04), 0.5, 0.0, 1.0),
    "white_plastic": ((0.75, 0.75, 0.75), 0.5, 0.0, 1.0),
}
# A drawing that says HDPE without a color: black, as most field HDPE in the photos is.
CLASSES["hdpe"] = CLASSES["hdpe_black"]

# FIRST CAD appearance colors -> material, for parts without a drawing (hardware, bought parts).
# Other colors are used as albedo (sRGB to linear, capped at CAD_MAX_ALBEDO).
CAD_COLOR_CLASSES = {
    "E5EAED": "aluminum", "C0C0C0": "aluminum",  # SolidWorks aluminum appearances
    "878C8C": "steel", "7F7F7F": "steel",
    "CAD1EE": "polycarbonate", "DDE8FF": "polycarbonate",  # FE-00082 (polycarbonate) carries CAD1EE
    "FF2B2B": "alliance_red", "023DD2": "alliance_blue",
    "000000": "black_plastic", "1A1A1A": "black_plastic",
    "FFFFFF": "white_plastic", "F4F4F4": "white_plastic",
}
CAD_MAX_ALBEDO = 0.8
TAPE = {"white": (0.8, 0.8, 0.8), "red": CLASSES["alliance_red"][0], "blue": CLASSES["alliance_blue"][0]}


def manifest_entry() -> dict:
    return {"classes": {k: list(v) for k, v in CLASSES.items()}, "color_classes": dict(CAD_COLOR_CLASSES),
            "max_albedo": CAD_MAX_ALBEDO}
