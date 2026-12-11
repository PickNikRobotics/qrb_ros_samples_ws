cmake_minimum_required(VERSION 3.16)

project(qrb_followme)

#
# Dependencies
#

find_package(ament_cmake REQUIRED)

#
# Install MoveIt Pro application resources
#

install(
  DIRECTORY
    config
    description
    launch
    objectives
  DESTINATION share/${PROJECT_NAME}
)

#
# Install README if present
#

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/README.md")
  install(
    FILES README.md
    DESTINATION share/${PROJECT_NAME}
  )
endif()

#
# Reuse simulation resources from qrb_remote_assistant_sim.
#
# Use relative symbolic links so that the installed workspace
# remains relocatable.
#
# Supports:
#   - colcon isolated install
#   - colcon merge install
#   - repeated installation
#

install(CODE [[

  # Current package installation prefix.
  set(followme_prefix "${CMAKE_INSTALL_PREFIX}")

  get_filename_component(
    prefix_name
    "${followme_prefix}"
    NAME
  )

  # Determine the remote assistant package prefix.
  if(prefix_name STREQUAL "qrb_followme")

    # Isolated install:
    #
    # install/qrb_followme/
    # install/qrb_remote_assistant_sim/

    get_filename_component(
      install_root
      "${followme_prefix}"
      DIRECTORY
    )

    set(remote_prefix
      "${install_root}/qrb_remote_assistant_sim"
    )

  else()

    # Merge install:
    #
    # install/share/qrb_followme/
    # install/share/qrb_remote_assistant_sim/

    set(remote_prefix "${followme_prefix}")

  endif()

  set(followme_desc
    "$ENV{DESTDIR}${followme_prefix}/share/qrb_followme/description"
  )

  set(remote_desc
    "$ENV{DESTDIR}${remote_prefix}/share/qrb_remote_assistant_sim/description"
  )

  # Ensure required source package is installed.
  if(NOT EXISTS "${remote_desc}/office_walls.xml")
    message(FATAL_ERROR
      "qrb_remote_assistant_sim resources not found: ${remote_desc}"
    )
  endif()

  # Create relative symbolic link.
  function(create_resource_link source destination)

    if(NOT EXISTS "${source}")
      message(FATAL_ERROR
        "Shared resource does not exist: ${source}"
      )
    endif()

    get_filename_component(
      destination_dir
      "${destination}"
      DIRECTORY
    )

    file(MAKE_DIRECTORY "${destination_dir}")

    file(RELATIVE_PATH
      relative_source
      "${destination_dir}"
      "${source}"
    )

    # Remove an existing symbolic link.
    if(IS_SYMLINK "${destination}")
      file(REMOVE "${destination}")
    elseif(EXISTS "${destination}")
      message(FATAL_ERROR
        "Cannot replace existing non-symlink resource: ${destination}"
      )
    endif()

    file(CREATE_LINK
      "${relative_source}"
      "${destination}"
      SYMBOLIC
      RESULT result
    )

    if(NOT result STREQUAL "0")
      message(FATAL_ERROR
        "Failed to create resource link: ${destination}: ${result}"
      )
    endif()

    message(STATUS
      "Linked ${destination} -> ${relative_source}"
    )

  endfunction()

  #
  # Shared office XML files
  #

  foreach(name IN ITEMS
      office_walls.xml
      office_furniture.xml
  )

    create_resource_link(
      "${remote_desc}/${name}"
      "${followme_desc}/${name}"
    )

  endforeach()

  #
  # Shared simulation assets
  #
  # MaleVisitorOnPhone remains local to qrb_followme.
  #

  foreach(name IN ITEMS
      Coke
      ACE_Coffee_Mug_Kristen_16_oz_cup
      MaleVisitorSit
      Sofa
      OfficeChairGrey
      WhiteCabinet
      FemaleVisitorSit
      FemaleVisitor
      FoodCourtTable1
      wheelTec_AMR_mini.STL
      MonitorAndKeyboard
      VisitorKidSit
  )

    create_resource_link(
      "${remote_desc}/assets/${name}"
      "${followme_desc}/assets/${name}"
    )

  endforeach()

]])

#
# Ament package
#

ament_package()
