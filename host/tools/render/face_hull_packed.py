"""Baked face hull tables: per-camera calibration and the packed hull grids (face_hull bakes them)."""

#: Per-camera native-resolution 6-DoF calibration `(dfov, dtx, dty, dtz, dcx_px, dcy_px)`.
CAM_DELTAS: dict[str, tuple[float, ...]] = {
    'front': (0.0000, 0.0000, 0.0000, 0.0000, 3.5000, 1.5000),
    'profile90': (0.0280, -0.1120, 0.6600, 0.0000, -5.7850, 0.2850, -0.4900),
    'threeQuarter': (0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 2.3555),
    'rear': (1.0540, 0.2920, 0.1050, 1.2000, 1.8050, -11.0850, 0.1400),
}

#: Byte-delta 2D-Lorenzo compressed base64 tables (`head_dr`, `neck_xz`, `panel_grids`, `front_outer_x`).
HULL_PACKED = (
    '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'
    'WYTs+VPH8jyfWShxHNgROHGEIDBMoZqj5k8cS1w8FxyDh35H5Tq04Te0QGAlhDzSAa7BE0iKqZrn4dL7I9PjSC2BJrE3'
    '+D68EU5gD+UZjOOCnp05Hz9MVB3KC9Cvjxi1vDK7k5aTo+NjjuuY2CjCGr1KEY+OQa19zJOY8ViBmDcJF/Nmjt8yYiUi'
    'HLYXrRvExClSIqdxB8yIPjImVFx33Nj+DNaxHhH2IDH3LRvF/J44N1DUnKGmHtfRkL61KGRaxGQT+XH6Yx9GCyln9yC5'
    '1uB0I88flWOZ2Vsb3773R30T8olfmdvJ0x2Xx/RJ+pf5IGcj1/16tbNUxHOmQyePP4HsVFNZr+/Rz3r/rGdacYzXHB1u'
    'iL5LMl9aah3TOff18l30/ZWVbtz2YDBhNvS+ndBf3p3c/5//mN0L12mjQQS5iik+wtokr6r/uC/fR24U8RVLu0Yy4bXj'
    'ZaoH+3Ta70WkMOEJuec6gEpUMJRTe0z6Hb3U4eAEALjG9z8o+l9S/X92/XeK/v2N2SxWP9M7ddPJ/nuDeev6qf49wfz6'
    '/Fr/bcH0xEL/vtAz+2n/fcG8+5rs3x/MPZui/7FgbhuKT/ZOV/R3Zq6hzxrp6HzPpfSEubxMT5mLa/QV8+wcfa03rP2/'
    'm8F1+z9m8FL9PbP70ujZ3u5o+znzXzc/85Q5/87v/Fbv03fIxDy8eIs2n/NvDOb88La53j89f8uiefziz62aJy7dtm4u'
    'XN5Y7z19dSUxF66tNubC1eOT3le2lkfmy3UYmifT8ba5sHZl0Ht68cWpeXzxytT8w/KLpXls/ceh94WTPxLm4Y0db/7q'
    'xDNLvU9vfO3N5uHVf32j+fuF79xsvjh3qdP7Rjf5pnk6ua//y8Fc6Nx33jzWvfPfel9KTzxvvmDnx+axOiXzWafS3uM1'
    'FeaxsSjM5yc01/tiTV3zMNEx85cpLZkHCtro/fkcnTb9P0WofoPp/xEO/a2m/3t4/FovPt5j+r+Jx7nZo9d/Px490zd4'
    '/Ibp/w4e7zL938XjHb3+H+PxdtP/Qzx+xcD6RHfz1ES/0Hsg0O2m34cPnTUfD/T63l8Q3WIeIHqdeTBAg4c8ner9jaNT'
    '5kHCxycI7z4h8O6viW42nyQ6bv7W0Urv0UDz5jOBcvM5sJJ5BB7duwCsmEfhMeYRyR/AZu8J/vZ5oOpf2hxBxCZ/Jqq9'
    '7JeeeUoMc6HTlndtRkXZzI9iIUM3UtNYWGYHE8UyPzk6dXvBceims4gn6DC1OYiqB1XgjEFfpuNFUItOxXN33WF/qFQH'
    '3sYcauNsnZgfKK9jtOvEHM1SOgE/U8b1jbOaKotkMeXVUOOFfZ3NSnuo6/c4UYkVHrJaNxZZWzmBbnRTikzMWJALUI7Z'
    'jncpuZBxSrThIpZXniur+F2Gth72oh3X7iEpy6pBhFUKVayaMlsGcfO8exYcMcFkujMtmhR5ehirxrvszDUUIjugTDEe'
    'LDRnJ5sL60MQxni0Pjm+vd38PArVUG8ez8XWC2+59ftM/NWCbsgNu2vbHCma1xYv+LX0yc5tMVosrL5m6bu7OyeucizQ'
    'tV2fjq//4v/awRtws4RbCXv6pvJqtSwZIjG1bEMk7Bra+5vYRpWVKVX7KPGbsu4gbU1wE8JFuqQCie20sXw5gnPJYP66'
    'kq5GRoEknwkS1iozzq8yR1brYq7YG1cBqYALIjt2sr42aaznTBah9qreSNoQRrFmrdorJI7PPqlrxxko6xrccGthnpNC'
    'xXdBDQzItxfxQgsJWSdmSEHGuyjgm1E1fimfP7aytpbkaZboFzfWwpWBoPlU88XJ+uByhqu71WSsE5ngRsRXmjqrzQ7p'
    'UZUVTmcdFfJhSoNtfxKZ0Kr3VWbFiblylybTuWIqcQW1OnSyqseZ9CluoQqaSmUXf0hFc0zrwU1ZvfzstpK3XwEi5zYX'
    'usOmWbmOUisROU5+UHxv/Y5La6jXbi2fez7Pf2n4jN1AiczXNv6ke3Fvcir4V0xdX23//229qZum4TSAC/sx+7qcXXnS'
    'CJ4UM4BYdI3blC6SSaAxYzfSD9dXEy54Z3leoCrmFDS7MbKzS8i2snTtHLItMw8yq3hT2FbmMcPz8U6HZw4tk8nZ1Qyz'
    'JvFNMs1uoyJXvdpebf9H7adq/bG/'
)
