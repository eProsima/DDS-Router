# Copyright 2022 Proyectos y Sistemas de Mantenimiento SL (eProsima).
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

#####################################
# Yaml DdsRouter Configuration Test #
#####################################

set(TEST_NAME YamlReaderConfigurationTest)

set(TEST_SOURCES
        YamlReaderConfigurationTest.cpp
        ${PROJECT_SOURCE_DIR}/src/cpp/YamlReaderConfiguration.cpp
        ${PROJECT_SOURCE_DIR}/src/cpp/YamlReader_configuration.cpp
    )

set(TEST_LIST
        error_loading_yaml
        configuration_version_not_supported
        configuration_version_deprecated
        valid_yaml_invalid_config
        get_ddsrouter_configuration_no_version
        version_negative_cases
        number_of_threads
        remove_unused_entities
        discovery_trigger
        forward_unregisters
        valid_routes
        invalid_routes
        history_depth
        max_tx_rate
        max_rx_rate
        downsampling
        xml_participant_endpoint_qos_mode
    )

set(TEST_EXTRA_LIBRARIES
        yaml-cpp
        fastcdr
        fastdds
        cpp_utils
        ddspipe_core
        ddspipe_participants
        ddspipe_yaml
        ddsrouter_core
    )

file(GLOB_RECURSE TEST_NEEDED_SOURCES
    RELATIVE ${CMAKE_CURRENT_SOURCE_DIR}
    "empty_file.yaml"
)

add_unittest_executable(
    "${TEST_NAME}"
    "${TEST_SOURCES}"
    "${TEST_LIST}"
    "${TEST_EXTRA_LIBRARIES}"
    "${TEST_NEEDED_SOURCES}")

#####################################
# Yaml DdsRouter Configuration Test #
#####################################

set(TEST_NAME YamlGetConfigurationDdsRouterTest)

set(TEST_SOURCES
        YamlGetConfigurationDdsRouterTest.cpp
        ${PROJECT_SOURCE_DIR}/src/cpp/CommandlineArgsRouter.cpp
        ${PROJECT_SOURCE_DIR}/src/cpp/YamlReaderConfiguration.cpp
        ${PROJECT_SOURCE_DIR}/src/cpp/YamlReader_configuration.cpp
    )

set(TEST_LIST
        get_ddsrouter_configuration_trivial
        get_ddsrouter_configuration_ros_case
        get_ddsrouter_configuration_yaml_vs_commandline
    )

set(TEST_EXTRA_LIBRARIES
        yaml-cpp
        fastcdr
        fastdds
        cpp_utils
        ddspipe_core
        ddspipe_participants
        ddspipe_yaml
        ddsrouter_core
    )

add_unittest_executable(
    "${TEST_NAME}"
    "${TEST_SOURCES}"
    "${TEST_LIST}"
    "${TEST_EXTRA_LIBRARIES}")
