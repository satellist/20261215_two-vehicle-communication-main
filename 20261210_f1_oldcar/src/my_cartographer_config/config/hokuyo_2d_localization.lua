include "hokuyo_2d.lua"

-- Limit submaps from the live localization trajectory.
TRAJECTORY_BUILDER.pure_localization_trimmer = {
  max_submaps_to_keep = 3,
}

return options
