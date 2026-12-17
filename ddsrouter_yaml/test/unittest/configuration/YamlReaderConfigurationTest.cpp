// Copyright 2022 Proyectos y Sistemas de Mantenimiento SL (eProsima).
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <iostream>
#include <map>
#include <set>
#include <string>

#include <cpp_utils/testing/gtest_aux.hpp>
#include <gtest/gtest.h>

#include <ddspipe_core/types/topic/dds/DdsTopic.hpp>
#include <ddspipe_participants/configuration/XmlParticipantConfiguration.hpp>
#include <ddspipe_yaml/yaml_configuration_tags.hpp>
#include <ddspipe_yaml/testing/generate_yaml.hpp>

#include <ddsrouter_yaml/YamlReaderConfiguration.hpp>

using namespace eprosima;

/**
 * Test errors loading a whole DDS Router Configuration from yaml files.
 *
 * CASES:
 * - Non-existent file
 * - Empty file
 */
TEST(YamlReaderConfigurationTest, error_loading_yaml)
{
    // Non-existent file
    {
        try
        {
            ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration_from_file(
                "./non_existent_file.yaml");
            FAIL() << "Expected eprosima::utils::ConfigurationException with "
                   << "'Error loading DDS Router configuration from yaml'.\n";
        }
        catch (const utils::ConfigurationException& e)
        {
            EXPECT_NE(std::string(e.what()).find("Error loading DDSRouter configuration from file: <"),
                    std::string::npos)
                << "Failed for non-existent file.\nActual message: " << e.what();
        }
        catch (const std::exception& e)
        {
            FAIL() << "Expected eprosima::utils::ConfigurationException but "
                   << "caught a different exception when loading non-existent file.\n"
                   << "Actual message: " << e.what();
        }
    }

    // Empty file
    {
        try
        {
            ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration_from_file("./empty_file.yaml");
            FAIL() << "Expected eprosima::utils::ConfigurationException with "
                   << "'Error loading DDS Router configuration from yaml'.\n";
        }
        catch (const utils::ConfigurationException& e)
        {
            EXPECT_NE(std::string(e.what()).find("Error loading DDSRouter configuration from file: <"),
                    std::string::npos)
                << "Failed for empty file.\nActual message: " << e.what();
            EXPECT_NE(std::string(e.what()).find("yaml node is null"), std::string::npos)
                << "Failed for empty file.\nActual message: " << e.what();
        }
        catch (const std::exception& e)
        {
            FAIL() << "Expected eprosima::utils::ConfigurationException but "
                   << "caught a different exception when loading empty file.\n"
                   << "Actual message: " << e.what();
        }
    }
}

/**
 * Test load a whole DDS Router Configuration from yaml node for invalid versions of yaml.
 *
 * CASES:
 * - V_1_0
 * - V_2_0
 * - V_3_0
 * - V_3_1
 */
TEST(YamlReaderConfigurationTest, configuration_version_not_supported)
{
    std::vector<const char*> yml_versions =
    {
        "v1.0",
        "v2.0",
        "v3.0",
        "v3.1"
    };

    const char* yml_trivial_config =
    {
        // trivial configuration
        "version: %s\n"
        "participants:\n"
        "  - name: EchoParticipant\n"
        "    kind: echo\n"
        "  - name: SimpleParticipant\n"
        "    kind: local\n"
    };

    for (const char* yml_version : yml_versions)
    {
        std::string st = yml_trivial_config;
        st.replace(st.find("%s"), 2, yml_version);
        Yaml yml = YAML::Load(st);

        // Load configuration
        try
        {
            ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);
            FAIL() << "Expected eprosima::utils::ConfigurationException with "
                   << "'The yaml configuration version ... is no longer supported. Please update to ...'.\n";
        }
        catch (const utils::ConfigurationException& e)
        {
            EXPECT_NE(std::string(e.what()).find("is no longer supported. Please update to"), std::string::npos)
                << "Failed for file:\n'" << st << "'\nActual message: " << e.what();
        }
        catch (const std::exception& e)
        {
            FAIL() << "Expected eprosima::utils::ConfigurationException but "
                   << "caught a different exception for file:\n'"
                   << st << "'\n"
                   << "Actual message: " << e.what();
        }
    }
}

/**
 * Test load a whole DDS Router Configuration from yaml node for deprecated versions of yaml.
 *
 * CASES:
 * - V_4_0
 */
TEST(YamlReaderConfigurationTest, configuration_version_deprecated)
{
    std::vector<const char*> yml_versions =
    {
        "v4.0"
    };

    const char* yml_trivial_config =
    {
        // trivial configuration
        "version: %s\n"
        "participants:\n"
        "  - name: EchoParticipant\n"
        "    kind: echo\n"
        "  - name: SimpleParticipant\n"
        "    kind: local\n"
    };

    for (const char* yml_version : yml_versions)
    {
        std::string st = yml_trivial_config;
        st.replace(st.find("%s"), 2, yml_version);
        Yaml yml = YAML::Load(st);

        // Ensure warning is thrown
        eprosima::fastdds::dds::Log::SetVerbosity(eprosima::fastdds::dds::Log::Kind::Warning); // set verbosity to warning
        testing::internal::CaptureStderr();

        ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);

        eprosima::fastdds::dds::Log::Flush();
        std::string output = testing::internal::GetCapturedStderr();
        ASSERT_NE(output.find("The yaml configuration version"), std::string::npos) // the string is different from not found
            << "Failed for file:\n'" << st << "'\n";
        ASSERT_NE(output.find("is deprecated and will be removed in a future release. Please update"),
                std::string::npos)
            << "Failed for file:\n'" << st << "'\n";

        eprosima::fastdds::dds::Log::SetVerbosity(eprosima::fastdds::dds::Log::Kind::Error); // restore verbosity
    }
}


/**
 * Test load a whole DDS Router Configuration from yaml that is not a valid router configuration.
 *
 * CASES:
 * - Duplicated route for the same participant
 * - Duplicated topic-route for the same topic
 */
TEST(YamlReaderConfigurationTest, valid_yaml_invalid_config)
{
    std::vector<std::string> yml_configs =
    {
        "participants:\n"
        "  - name: P1\n"
        "    kind: echo\n"
        "  - name: P2\n"
        "    kind: echo\n"
        "  - name: P3\n"
        "    kind: echo\n"
        "routes:\n"         // Duplicated route for the same participant
        "  - src: P1\n"
        "    dst:\n"
        "      - P2\n"
        "  - src: P1\n"
        "    dst:\n"
        "      - P3\n",

        "participants:\n"
        "  - name: P1\n"
        "    kind: echo\n"
        "  - name: P2\n"
        "    kind: echo\n"
        "  - name: P3\n"
        "    kind: echo\n"
        "topic-routes:\n"           // Duplicated topic-route for the same topic
        "  - name: HelloWorld\n"
        "    type: HelloWorld\n"
        "    routes:\n"
        "      - src: P1\n"
        "        dst:\n"
        "          - P2\n"
        "  - name: HelloWorld\n"
        "    type: HelloWorld\n"
        "    routes:\n"
        "      - src: P2\n"
        "        dst:\n"
        "          - P3\n"
    };

    for (const std::string& st : yml_configs)
    {
        Yaml yml = YAML::Load(st);

        try
        {
            ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);
            FAIL() << "Expected eprosima::utils::ConfigurationException with "
                   << "'Error loading DDS Router configuration from yaml'.\n";
        }
        catch (const utils::ConfigurationException& e)
        {
            std::cout << "Error message: " << e.what() << std::endl;
            EXPECT_NE(std::string(e.what()).find("Error loading DDS Router configuration from yaml"), std::string::npos)
                << "Failed for file:\n'" << st << "'\nActual message: " << e.what();
        }
        catch (const std::exception& e)
        {
            FAIL() << "Expected eprosima::utils::ConfigurationException but "
                   << "caught a different exception for file:\n'"
                   << st << "'\n"
                   << "Actual message: " << e.what();
        }
    }
}

/**
 * Do not set Yaml version and get default configuration
 * (currently default is v5.0)
 *
 * CASES:
 * - trivial configuration of v5.0
 */
TEST(YamlReaderConfigurationTest, get_ddsrouter_configuration_no_version)
{
    // trivial configuration of v5.0
    {
        const char* yml_configuration =
                R"(
            participants:
              - name: "P1"
                kind: "echo"
              - name: "P2"
                kind: "echo"
            )";

        Yaml yml = YAML::Load(yml_configuration);

        // Load configuration
        ddsrouter::core::DdsRouterConfiguration configuration_result =
                ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);

        // Check is valid
        utils::Formatter error_msg;
        ASSERT_TRUE(configuration_result.is_valid(error_msg)) << error_msg;
    }
}

/**
 * Test error in version tag
 *
 * CASES:
 * - not existing version
 * - get wrongly defined yaml with default version (v5.0)
 */
TEST(YamlReaderConfigurationTest, version_negative_cases)
{
    // not existing version
    {
        // trivial configuration
        const char* yml_configuration =
                R"(
            version: v0.0
            participants:
              - name: "P1"
                kind: "echo"
              - name: "P2"
                kind: "echo"
            )";

        Yaml yml = YAML::Load(yml_configuration);

        // Load configuration
        ASSERT_THROW(
            ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml),
            utils::ConfigurationException);
    }
    // trivial configuration of default version is not correct
    {
        const char* yml_configuration =
                R"(
              - name: "P1"
                kind: "echo"
              - name: "P2"
                kind: "echo"
            )";

        Yaml yml = YAML::Load(yml_configuration);

        // Load configuration and check is not valid
        ASSERT_THROW(
            ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml),
            utils::ConfigurationException);
    }
}

/**
 * Test load the number of threads in the configuration
 *
 * CASES:
 * - trivial configuration
 */
TEST(YamlReaderConfigurationTest, number_of_threads)
{
    const char* yml_configuration =
            // trivial configuration
            R"(
        version: v5.0
        participants:
          - name: "P1"
            kind: "echo"
          - name: "P2"
            kind: "echo"
        )";
    Yaml yml = YAML::Load(yml_configuration);

    std::vector<unsigned int> test_cases = {1, 2, 10, 20, 42, 100};

    for (unsigned int test_case : test_cases)
    {
        Yaml yml_specs;
        yml_specs[ddspipe::yaml::NUMBER_THREADS_TAG] = test_case;
        yml[ddspipe::yaml::SPECS_TAG] = yml_specs;

        // Load configuration
        ddsrouter::core::DdsRouterConfiguration configuration_result =
                ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);

        // Check threads are correct
        ASSERT_EQ(test_case, configuration_result.advanced_options.number_of_threads);
    }
}

/**
 * Test setting remove unused entities in the configuration.
 *
 * CASES:
 * - trivial configuration
 */
TEST(YamlReaderConfigurationTest, remove_unused_entities)
{
    const char* yml_configuration =
            // trivial configuration
            R"(
        version: v5.0
        participants:
          - name: "P1"
            kind: "echo"
          - name: "P2"
            kind: "echo"
        )";
    Yaml yml = YAML::Load(yml_configuration);

    std::vector<bool> test_cases = {false, true};

    for (bool test_case : test_cases)
    {
        Yaml yml_specs;
        yml_specs[ddspipe::yaml::REMOVE_UNUSED_ENTITIES_TAG] = test_case;
        yml[ddspipe::yaml::SPECS_TAG] = yml_specs;

        // Load configuration
        ddsrouter::core::DdsRouterConfiguration configuration_result =
                ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);

        // Check remove unused entities is correct
        ASSERT_EQ(test_case, configuration_result.advanced_options.remove_unused_entities);
    }
}

/**
 * Test setting the discovery trigger in the configuration.
 *
 * CASES:
 * - trivial configuration
 */
TEST(YamlReaderConfigurationTest, discovery_trigger)
{
    const char* yml_configuration =
            // trivial configuration
            R"(
        version: v5.0
        participants:
          - name: "P1"
            kind: "echo"
          - name: "P2"
            kind: "echo"
        )";
    Yaml yml = YAML::Load(yml_configuration);

    std::vector<std::string> test_cases = {"reader", "writer", "any", "none"};

    for (const auto& test_case : test_cases)
    {
        Yaml yml_specs;
        yml_specs[ddspipe::yaml::DISCOVERY_TRIGGER_TAG] = test_case;
        yml[ddspipe::yaml::SPECS_TAG] = yml_specs;

        // Load configuration
        ddsrouter::core::DdsRouterConfiguration configuration_result =
                ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);

        // Check that the discovery trigger has been set correctly
        if (test_case == "reader")
        {
            ASSERT_EQ(ddspipe::core::DiscoveryTrigger::READER, configuration_result.advanced_options.discovery_trigger);
        }
        else if (test_case == "writer")
        {
            ASSERT_EQ(ddspipe::core::DiscoveryTrigger::WRITER, configuration_result.advanced_options.discovery_trigger);
        }
        else if (test_case == "none")
        {
            ASSERT_EQ(ddspipe::core::DiscoveryTrigger::NONE, configuration_result.advanced_options.discovery_trigger);
        }
        else if (test_case == "any")
        {
            ASSERT_EQ(ddspipe::core::DiscoveryTrigger::ANY, configuration_result.advanced_options.discovery_trigger);
        }

    }
}

/**
 * Test setting the forwarding of unregister messages as a Topic QoS.
 *
 * CASES:
 * - forward-unregisters in the QoS of manual topics (with and without participants), and not set
 * - forward-unregisters in the QoS of a participant
 * - forward-unregisters in the specs QoS
 */
TEST(YamlReaderConfigurationTest, forward_unregisters)
{
    auto make_topic = [](const std::string& name, const std::string& type)
            {
                ddspipe::core::types::DdsTopic topic;
                topic.m_topic_name = name;
                topic.type_name = type;
                return topic;
            };

    // Manual topics and participants
    {
        const char* yml_configuration =
                R"(
            version: v5.0
            participants:
              - name: "P1"
                kind: "echo"
              - name: "P2"
                kind: "local"
                domain: 0
                qos:
                  forward-unregisters: true
            topics:
              - name: "my_topic"
                qos:
                  forward-unregisters: true
              - name: "fleet_*"
                type: "FleetState"
                qos:
                  forward-unregisters: true
                participants:
                  - "P1"
              - name: "other_topic"
                qos:
                  max-tx-rate: 10
            )";
        Yaml yml = YAML::Load(yml_configuration);

        ddsrouter::core::DdsRouterConfiguration configuration_result =
                ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);
        const auto& ddspipe_configuration = configuration_result.ddspipe_configuration;

        // Not set in the specs QoS
        ASSERT_FALSE(configuration_result.advanced_options.topic_qos.forward_unregisters.is_set());

        // Set for all participants
        auto manual_topics = ddspipe_configuration.get_manual_topics(make_topic("my_topic", "MyType"));
        ASSERT_EQ(manual_topics.size(), 1u);
        ASSERT_TRUE(manual_topics[0].first->topic_qos.get_reference().forward_unregisters.is_set());
        ASSERT_TRUE(manual_topics[0].first->topic_qos.get_reference().forward_unregisters);
        ASSERT_TRUE(manual_topics[0].second.empty());

        // Set for some participants
        manual_topics = ddspipe_configuration.get_manual_topics(make_topic("fleet_1", "FleetState"));
        ASSERT_EQ(manual_topics.size(), 1u);
        ASSERT_TRUE(manual_topics[0].first->topic_qos.get_reference().forward_unregisters.is_set());
        ASSERT_TRUE(manual_topics[0].first->topic_qos.get_reference().forward_unregisters);
        ASSERT_EQ(manual_topics[0].second, std::set<ddspipe::core::types::ParticipantId>({"P1"}));

        // Not set, so it does not overwrite the value configured elsewhere
        manual_topics = ddspipe_configuration.get_manual_topics(make_topic("other_topic", "MyType"));
        ASSERT_EQ(manual_topics.size(), 1u);
        ASSERT_FALSE(manual_topics[0].first->topic_qos.get_reference().forward_unregisters.is_set());
        ASSERT_FALSE(manual_topics[0].first->topic_qos.get_reference().forward_unregisters);

        // No manual topic
        ASSERT_TRUE(ddspipe_configuration.get_manual_topics(make_topic("fleet_1", "OtherType")).empty());

        // Participants QoS
        for (const auto& participant : configuration_result.participants_configurations)
        {
            const auto& topic_qos = participant.second->topic_qos;
            if (participant.second->id == "P2")
            {
                ASSERT_TRUE(topic_qos.forward_unregisters.is_set());
                ASSERT_TRUE(topic_qos.forward_unregisters);
            }
            else
            {
                ASSERT_FALSE(topic_qos.forward_unregisters.is_set());
                ASSERT_FALSE(topic_qos.forward_unregisters);
            }
        }
    }

    // Do not leak the specs QoS to other tests, even if an assertion fails (an ASSERT returns from the test)
    struct SpecsQoSReset
    {
        ~SpecsQoSReset()
        {
            ddspipe::core::types::TopicQoS::default_topic_qos.unset();
        }

    } specs_qos_reset;

    // Specs QoS
    for (bool test_case : {true, false})
    {
        const char* yml_configuration =
                R"(
            version: v5.0
            participants:
              - name: "P1"
                kind: "echo"
              - name: "P2"
                kind: "echo"
            )";
        Yaml yml = YAML::Load(yml_configuration);
        yml[ddspipe::yaml::SPECS_TAG][ddspipe::yaml::SPECS_QOS_TAG][ddspipe::yaml::QOS_FORWARD_UNREGISTERS_TAG] =
                test_case;

        ddsrouter::core::DdsRouterConfiguration configuration_result =
                ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);

        ASSERT_TRUE(configuration_result.advanced_options.topic_qos.forward_unregisters.is_set());
        ASSERT_EQ(configuration_result.advanced_options.topic_qos.forward_unregisters, test_case);

        // The specs QoS are the default of every Topic QoS created from now on
        ASSERT_EQ(ddspipe::core::types::TopicQoS().forward_unregisters, test_case);
    }
}

/**
 * Test setting routes and topic routes in the configuration.
 *
 * CASES:
 * - trivial configuration
 */
TEST(YamlReaderConfigurationTest, valid_routes)
{
    const char* yml_configuration =
            R"(
        version: v5.0
        participants:
          - name: "P1"
            kind: "echo"
          - name: "P2"
            kind: "echo"
        routes:
          - src: P1
            dst:
              - P2
          - src: P2
            dst:
              - P1
        )";
    Yaml yml = YAML::Load(yml_configuration);

    // Load configuration
    ddsrouter::core::DdsRouterConfiguration configuration_result =
            ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);

    // Check that the configuration is valid
    utils::Formatter error_msg;
    ASSERT_TRUE(configuration_result.is_valid(error_msg));
}

/**
 * Test setting invalid routes in the configuration.
 *
 * CASES:
 * - trivial configuration
 */
TEST(YamlReaderConfigurationTest, invalid_routes)
{
    const char* yml_configuration =
            // trivial configuration
            R"(
        version: v5.0
        participants:
          - name: "P1"
            kind: "echo"
          - name: "P2"
            kind: "echo"
        routes:
          - src: P8
            dst:
              - P5
        )";
    Yaml yml = YAML::Load(yml_configuration);

    // Load configuration
    ddsrouter::core::DdsRouterConfiguration configuration_result =
            ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);

    // Check the configuration is invalid
    utils::Formatter error_msg;
    ASSERT_FALSE(configuration_result.is_valid(error_msg));
}

/**
 * Test load of maximum history depth in the configuration
 *
 * CASES:
 * - trivial configuration
 */
TEST(YamlReaderConfigurationTest, history_depth)
{
    const char* yml_configuration =
            // trivial configuration
            R"(
        version: v5.0
        participants:
          - name: "P1"
            kind: "echo"
          - name: "P2"
            kind: "echo"
        )";
    Yaml yml = YAML::Load(yml_configuration);

    std::vector<unsigned int> test_cases = {10, 100, 1000, 5000, 10000};

    for (unsigned int test_case : test_cases)
    {
        Yaml yml_topic_qos;
        Yaml yml_specs;

        yml_topic_qos[ddspipe::yaml::QOS_HISTORY_DEPTH_TAG] = test_case;
        yml_specs[ddspipe::yaml::SPECS_QOS_TAG] = yml_topic_qos;
        yml[ddspipe::yaml::SPECS_TAG] = yml_specs;

        // Load configuration
        ddsrouter::core::DdsRouterConfiguration configuration_result =
                ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);

        // Check max history depth is correct
        ASSERT_EQ(test_case, configuration_result.advanced_options.topic_qos.history_depth);
    }
}

/**
 * Test load of max transmission rate in the configuration
 *
 * CASES:
 * - trivial configuration
 */
TEST(YamlReaderConfigurationTest, max_tx_rate)
{
    const char* yml_configuration =
            // trivial configuration
            R"(
        version: v5.0
        participants:
          - name: "P1"
            kind: "echo"
          - name: "P2"
            kind: "echo"
        )";
    Yaml yml = YAML::Load(yml_configuration);

    std::vector<unsigned int> test_cases = {0, 10, 100, 1000, 5000, 10000};

    for (unsigned int test_case : test_cases)
    {
        Yaml yml_topic_qos;
        Yaml yml_specs;

        yml_topic_qos[ddspipe::yaml::QOS_MAX_TX_RATE_TAG] = test_case;
        yml_specs[ddspipe::yaml::SPECS_QOS_TAG] = yml_topic_qos;
        yml[ddspipe::yaml::SPECS_TAG] = yml_specs;

        // Load configuration
        ddsrouter::core::DdsRouterConfiguration configuration_result =
                ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);

        // Check max history depth is correct
        ASSERT_EQ(test_case, configuration_result.advanced_options.topic_qos.max_tx_rate);
    }
}

/**
 * Test load of max reception rate in the configuration
 *
 * CASES:
 * - trivial configuration
 */
TEST(YamlReaderConfigurationTest, max_rx_rate)
{
    const char* yml_configuration =
            // trivial configuration
            R"(
        version: v5.0
        participants:
          - name: "P1"
            kind: "echo"
          - name: "P2"
            kind: "echo"
        )";
    Yaml yml = YAML::Load(yml_configuration);

    std::vector<unsigned int> test_cases = {0, 10, 100, 1000, 5000, 10000};

    for (unsigned int test_case : test_cases)
    {
        Yaml yml_topic_qos;
        Yaml yml_specs;

        yml_topic_qos[ddspipe::yaml::QOS_MAX_RX_RATE_TAG] = test_case;
        yml_specs[ddspipe::yaml::SPECS_QOS_TAG] = yml_topic_qos;
        yml[ddspipe::yaml::SPECS_TAG] = yml_specs;

        // Load configuration
        ddsrouter::core::DdsRouterConfiguration configuration_result =
                ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);

        // Check max history depth is correct
        ASSERT_EQ(test_case, configuration_result.advanced_options.topic_qos.max_rx_rate);
    }
}

/**
 * Test load of downsampling in the configuration
 *
 * CASES:
 * - trivial configuration
 */
TEST(YamlReaderConfigurationTest, downsampling)
{
    const char* yml_configuration =
            // trivial configuration
            R"(
        version: v5.0
        participants:
          - name: "P1"
            kind: "echo"
          - name: "P2"
            kind: "echo"
        )";
    Yaml yml = YAML::Load(yml_configuration);

    std::vector<unsigned int> test_cases = {1, 10, 100, 1000, 5000, 10000};

    for (unsigned int test_case : test_cases)
    {
        Yaml yml_topic_qos;
        Yaml yml_specs;

        yml_topic_qos[ddspipe::yaml::QOS_DOWNSAMPLING_TAG] = test_case;
        yml_specs[ddspipe::yaml::SPECS_QOS_TAG] = yml_topic_qos;
        yml[ddspipe::yaml::SPECS_TAG] = yml_specs;

        // Load configuration
        ddsrouter::core::DdsRouterConfiguration configuration_result =
                ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(yml);

        // Check max history depth is correct
        ASSERT_EQ(test_case, configuration_result.advanced_options.topic_qos.downsampling);
    }
}

int main(
        int argc,
        char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}

/**
 * Test load of the endpoint QoS mode of the participants in the configuration.
 *
 * CASES:
 * - local participant (no XML endpoint profiles)    -> not an XML participant configuration (XML_DISABLED)
 * - XML participant without endpoint-qos-mode       -> XML_OVERRIDABLE (default)
 * - XML participant with xml-overridable            -> XML_OVERRIDABLE
 * - XML participant with xml-standalone             -> XML_STANDALONE
 * - XML participant with disabled                   -> XML_DISABLED
 * - XML participant with an unknown value           -> ConfigurationException
 * - endpoint-qos-mode in a participant that is not XML -> ConfigurationException
 */
TEST(YamlReaderConfigurationTest, xml_participant_endpoint_qos_mode)
{
    // One participant for each endpoint QoS mode
    {
        const char* yml_configuration =
                R"(
            version: v5.0
            participants:
              - name: local_participant
                kind: local
                domain: 0
              - name: xml_default_participant
                kind: xml
                profile: participant_profile
              - name: xml_overridable_participant
                kind: xml
                profile: participant_profile
                endpoint-qos-mode: xml-overridable
              - name: xml_standalone_participant
                kind: xml
                profile: participant_profile
                endpoint-qos-mode: xml-standalone
              - name: xml_disabled_participant
                kind: xml
                profile: participant_profile
                endpoint-qos-mode: disabled
            )";

        ddsrouter::core::DdsRouterConfiguration configuration =
                ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(YAML::Load(yml_configuration));

        std::map<std::string, std::shared_ptr<ddspipe::participants::ParticipantConfiguration>> participants;
        for (const auto& participant : configuration.participants_configurations)
        {
            participants[participant.second->id] = participant.second;
        }
        ASSERT_EQ(5u, participants.size());

        auto endpoint_qos_mode = [&participants](const std::string& name)
                {
                    auto xml_configuration =
                            std::dynamic_pointer_cast<ddspipe::participants::XmlParticipantConfiguration>(
                        participants.at(name));
                    EXPECT_NE(nullptr, xml_configuration) << name << " is not an XML participant";
                    return xml_configuration ? xml_configuration->endpoint_qos_mode
                                             : ddspipe::participants::EndpointQoSMode::XML_DISABLED;
                };

        // XML_DISABLED: the local participant is not an XML participant, so it never looks up XML endpoint profiles
        EXPECT_EQ(nullptr,
                std::dynamic_pointer_cast<ddspipe::participants::XmlParticipantConfiguration>(
                    participants.at("local_participant")));

        // XML_OVERRIDABLE
        EXPECT_EQ(ddspipe::participants::EndpointQoSMode::XML_OVERRIDABLE,
                endpoint_qos_mode("xml_default_participant"));
        EXPECT_EQ(ddspipe::participants::EndpointQoSMode::XML_OVERRIDABLE,
                endpoint_qos_mode("xml_overridable_participant"));

        // XML_STANDALONE
        EXPECT_EQ(ddspipe::participants::EndpointQoSMode::XML_STANDALONE,
                endpoint_qos_mode("xml_standalone_participant"));

        // XML_DISABLED: XML participant that does not look up XML endpoint profiles
        EXPECT_EQ(ddspipe::participants::EndpointQoSMode::XML_DISABLED,
                endpoint_qos_mode("xml_disabled_participant"));
    }

    // Unknown value
    {
        const char* yml_configuration =
                R"(
            version: v5.0
            participants:
              - name: P1
                kind: echo
              - name: P2
                kind: xml
                profile: participant_profile
                endpoint-qos-mode: xml-only
            )";

        EXPECT_THROW(
            ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(YAML::Load(yml_configuration)),
            utils::ConfigurationException);
    }

    // Set in a participant that is not XML
    {
        const char* yml_configuration =
                R"(
            version: v5.0
            participants:
              - name: P1
                kind: echo
              - name: P2
                kind: local
                endpoint-qos-mode: xml-standalone
            )";

        EXPECT_THROW(
            ddsrouter::yaml::YamlReaderConfiguration::load_ddsrouter_configuration(YAML::Load(yml_configuration)),
            utils::ConfigurationException);
    }
}
