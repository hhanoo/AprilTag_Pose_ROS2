# One marker group definition

string name                             # Group name (unique, non-empty)
int32[] marker_ids                      # Marker IDs (unique within the group)
int32 base_marker_id                    # Base marker ID, one of marker_ids
float64[] marker_offsets                # 6 values per marker [x, y, z, roll, pitch, yaw], m/rad, base-marker frame
