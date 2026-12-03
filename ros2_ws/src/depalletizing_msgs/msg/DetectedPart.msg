# One detected workpiece
# Units: mm and degrees, in base_link.

string id          # stable while the part stays in view (AprilTag ID on the real setup)
float64 x          # mm, centre of the part's footprint, in base_link
float64 y          # mm
float64 z          # mm, height of the top face (what a depth camera sees)
float64 yaw        # deg, direction of the long side, (-90, 90]
float64 length     # mm, long side
float64 width      # mm, short side (gripped across)
float64 height     # mm
float64 confidence # 0..1
