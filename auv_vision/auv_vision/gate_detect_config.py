# (Keypoint Order): Sol-Üst -> Sağ-Üst -> Sağ-Alt -> Sol-Alt
# ID : { 'name', 'width', 'height' }

GATE_PARTS_REGISTRY = {
    0: {
        'name': 'gate_left_leg',
        'offset_x': -1.524,   # -(3.048 / 2) -> boru merkez ekseninden eksenine 120 in
        'offset_y': 0.000,    # Üst 6 in ve alt 6 in PVC uçlar simetrik -> kılıf merkezi 0.0
        'height': 1.2192,     # Siyah+kırmızı kılıf: 2 x 609.60 mm (48.00 in)
        'width': 0.0762,      # 76.20 mm (3.00 in)
        'sigma_px': 3.0,
        'square': False
    },
    1: {
        'name': 'gate_survey_img',
        'offset_x': -0.762,   # -(3.048 / 4)
        'offset_y': -0.6095,  # -0.762 + (0.305 / 2)
        'height': 0.305,      # 304.8 mm (12.00 in)
        'width': 0.305,
        'sigma_px': 3.0,
        'square': True
    },
    2: {
        'name': 'gate_divider',
        'offset_x': 0.000,
        'offset_y': -0.4572,  # -0.762 + (0.6096 / 2)
        'height': 0.6096,     # 609.60 mm (24.00 in)
        'width': 0.0508,      # 50.80 mm (2.00 in)
        'sigma_px': 3.0,
        'square': False
    },
    3: {
        'name': 'gate_sar_img',
        'offset_x': 0.762,    # +(3.048 / 4)
        'offset_y': -0.6095,  # -0.762 + (0.305 / 2)
        'height': 0.305,      # 304.8 mm (12.00 in)
        'width': 0.305,
        'sigma_px': 3.0,
        'square': True
    },
    4: {
        'name': 'gate_right_leg',
        'offset_x': 1.524,    # +(3.048 / 2) -> boru merkez ekseninden eksenine 120 in
        'offset_y': 0.000,    # Üst 6 in ve alt 6 in PVC uçlar simetrik -> kılıf merkezi 0.0
        'height': 1.2192,     # Siyah+kırmızı kılıf: 2 x 609.60 mm (48.00 in)
        'width': 0.0762,      # 76.20 mm (3.00 in)
        'sigma_px': 3.0,
        'square': False
    }
}
