// Copyright 2021 Proyectos y Sistemas de Mantenimiento SL (eProsima).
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

#include <algorithm>
#include <iostream>
#include <set>
#include <string>

#include <fastdds/statistics/topic_names.hpp>

#include <cpp_utils/testing/gtest_aux.hpp>
#include <gtest/gtest.h>

#include <cpp_utils/exception/InitializationException.hpp>
#include <cpp_utils/exception/ConfigurationException.hpp>
#include <cpp_utils/Log.hpp>
#include <cpp_utils/utils.hpp>
#include <cpp_utils/testing/LogChecker.hpp>

#include <ddspipe_core/types/dds/TopicQoS.hpp>
#include <ddspipe_core/types/topic/dds/DdsTopic.hpp>
#include <ddspipe_core/types/topic/filter/WildcardDdsFilterTopic.hpp>

#include <ddsrouter_core/core/DdsRouter.hpp>
#include <ddsrouter_core/configuration/DdsRouterConfiguration.hpp>
#include <ddsrouter_core/testing/random_values.hpp>

using namespace eprosima;
using namespace eprosima::ddsrouter::core;
using namespace eprosima::ddsrouter::core::types;
using namespace eprosima::ddsrouter::core::testing;

/**
 * Test that creates a DdsRouter with a Pair of Participants of same kind.
 * It creates a DdsRouter with two Participants of same kind, starts it, then stops it and finally destroys it.
 *
 * This test will fail if it crashes.
 */
TEST(ImplementationsTest, pair_implementation)
{
    // TODO: Change to warning when fastdds warning:
    // [RTPS_MSG_OUT Warning] Error receiving data: receive_from: A blocking operation was interrupted by a call to WSACancelBlockingCall.:
    // A blocking operation was interrupted by a call to WSACancelBlockingCall. - 0000016CEBD18C10 (0000016CEBD17A40) ->
    // Function eprosima::fastdds::rtps::UDPChannelResource::Receive
    // test::LogChecker test_log_handler(utils::Log::Kind::Error);
    INSTANTIATE_LOG_TESTER(eprosima::utils::Log::Kind::Error, 0, 0);

    // For each Participant Kind
    for (ParticipantKind kind : VALUES_ParticipantKind)
    {
        // Generate configuration
        DdsRouterConfiguration configuration;
        configuration.participants_configurations.insert(
        {
            kind,
            random_participant_configuration(kind, 0)
        }
            );
        configuration.participants_configurations.insert(
        {
            kind,
            random_participant_configuration(kind, 1)
        }
            );

        // Create DdsRouter entity
        DdsRouter router(configuration);

        // Start DdsRouter
        router.start();

        // Stop DDS Router
        router.stop();

        // Let DdsRouter object destroy for the next iteration
    }
}

/**
 * Test that creates a DdsRouter with a Pair of Participants of same kind.
 * It creates a DdsRouter with two Participants of same kind, starts it with an active topic,
 * then stops it and finally destroys it.
 *
 * This test will fail if it crashes.
 */
TEST(ImplementationsTest, pair_implementation_with_topic)
{
    // TODO: Change to warning when fastdds warning:
    // [RTPS_MSG_OUT Warning] Error receiving data: receive_from: A blocking operation was interrupted by a call to WSACancelBlockingCall.:
    // A blocking operation was interrupted by a call to WSACancelBlockingCall. - 0000016CEBD18C10 (0000016CEBD17A40) ->
    // Function eprosima::fastdds::rtps::UDPChannelResource::Receive
    // test::LogChecker test_log_handler(utils::Log::Kind::Error);
    INSTANTIATE_LOG_TESTER(eprosima::utils::Log::Kind::Error, 0, 0);

    // For each Participant kind
    for (ParticipantKind kind : VALUES_ParticipantKind)
    {
        // Generate configuration
        DdsRouterConfiguration configuration;
        configuration.participants_configurations.insert(
        {
            kind,
            random_participant_configuration(kind, 0)
        }
            );
        configuration.participants_configurations.insert(
        {
            kind,
            random_participant_configuration(kind, 1)
        }
            );

        // Add topic
        eprosima::ddspipe::core::types::DdsTopic topic;
        topic.m_topic_name = "rt/chatter";
        topic.type_name = "std_msgs::msg::dds_::String_";
        configuration.ddspipe_configuration.builtin_topics.insert(
            utils::Heritable<eprosima::ddspipe::core::types::DdsTopic>::make_heritable(topic));

        // Create DdsRouter entity
        DdsRouter router(configuration);

        // Start DdsRouter
        router.start();

        // Stop DDS Router
        router.stop();

        // Let DdsRouter object destroy for the next iteration
    }
}

/**
 * Test that creates a DdsRouter with several Participants, one of each kind
 * It creates a DdsRouter with a Participant of each kind,
 * starts it with an active topic, then stops it and finally destroys it.
 *
 * This test will fail if it crashes.
 */
TEST(ImplementationsTest, all_implementations)
{
    // TODO: Change to warning when fastdds warning:
    // [RTPS_MSG_OUT Warning] Error receiving data: receive_from: A blocking operation was interrupted by a call to WSACancelBlockingCall.:
    // A blocking operation was interrupted by a call to WSACancelBlockingCall. - 0000016CEBD18C10 (0000016CEBD17A40) ->
    // Function eprosima::fastdds::rtps::UDPChannelResource::Receive
    // test::LogChecker test_log_handler(utils::Log::Kind::Error);
    INSTANTIATE_LOG_TESTER(eprosima::utils::Log::Kind::Error, 0, 0);

    {
        DdsRouterConfiguration configuration;

        // For each Participant Kind set it in configuration
        uint16_t participant_number = 0;
        for (ParticipantKind kind : VALUES_ParticipantKind)
        {
            // Add participant
            configuration.participants_configurations.insert(
            {
                kind,
                random_participant_configuration(kind, participant_number++)
            }
                );
        }

        // Create DdsRouter entity
        DdsRouter router(configuration);

        // Start DdsRouter
        router.start();

        // Stop DDS Router
        router.stop();

        // Let DdsRouter object destroy for the next iteration
    }
}

/**
 * Test that creates a DdsRouter with 3 simple configurations, 2 of them with same id, fails
 *
 * There is no easy way to test this case as the yaml will be ill-formed with two keys.
 * Thus, it must be implemented from a yaml in string format.
 */
TEST(ImplementationsTest, duplicated_ids_negative)
{
    DdsRouterConfiguration configuration;
    configuration.participants_configurations.insert(
    {
        ParticipantKind::simple,
        random_participant_configuration(ParticipantKind::simple, 0)
    }
        );
    configuration.participants_configurations.insert(
    {
        ParticipantKind::simple,
        random_participant_configuration(ParticipantKind::simple, 0)
    }
        );

    // Create DdsRouter entity
    ASSERT_THROW(DdsRouter router(configuration), eprosima::utils::ConfigurationException);
}

namespace {

/**
 * DdsRouter that exposes the configuration it uses, to check the defaults that it adds.
 */
class InspectableDdsRouter : public DdsRouter
{
public:

    using DdsRouter::DdsRouter;

    const DdsRouterConfiguration& configuration() const
    {
        return configuration_;
    }

};

DdsRouterConfiguration echo_pair_configuration()
{
    DdsRouterConfiguration configuration;
    configuration.participants_configurations.insert(
        {ParticipantKind::echo, random_participant_configuration(ParticipantKind::echo, 0)});
    configuration.participants_configurations.insert(
        {ParticipantKind::echo, random_participant_configuration(ParticipantKind::echo, 1)});
    return configuration;
}

ddspipe::core::types::DdsTopic dds_topic(
        const std::string& name)
{
    ddspipe::core::types::DdsTopic topic;
    topic.m_topic_name = name;
    topic.type_name = "SomeType";
    return topic;
}

} // namespace

/**
 * Test that the DdsRouter forwards the unregister messages of the Fast DDS Monitor Service status topic by default,
 * with a manual topic added after the configured ones.
 *
 * CASES:
 * - No manual topics configured: the default one only applies to the Monitor Service status topic
 * - Manual topic configured for the Monitor Service status topic: it goes first, so it takes precedence,
 *   and the configuration passed to the DdsRouter is not modified
 * - Specs Topic QoS configured: the default manual topic only sets forward-unregisters
 */
TEST(ImplementationsTest, default_monitor_service_topic_forward_unregisters)
{
    INSTANTIATE_LOG_TESTER(eprosima::utils::Log::Kind::Error, 0, 0);

    const auto monitor_service_topic = dds_topic(fastdds::statistics::MONITOR_SERVICE_TOPIC);

    // No manual topics configured
    {
        InspectableDdsRouter router(echo_pair_configuration());
        const auto& ddspipe_configuration = router.configuration().ddspipe_configuration;

        const auto manual_topics = ddspipe_configuration.get_manual_topics(monitor_service_topic);
        ASSERT_EQ(manual_topics.size(), 1u);
        ASSERT_TRUE(manual_topics[0].first->topic_qos.get_reference().forward_unregisters.is_set());
        ASSERT_TRUE(manual_topics[0].first->topic_qos.get_reference().forward_unregisters);
        ASSERT_TRUE(manual_topics[0].second.empty());

        ASSERT_TRUE(ddspipe_configuration.get_manual_topics(dds_topic("other_topic")).empty());
    }

    // Manual topic configured for the Monitor Service status topic
    {
        ddspipe::core::types::WildcardDdsFilterTopic user_topic;
        user_topic.topic_name.set_value(fastdds::statistics::MONITOR_SERVICE_TOPIC);
        user_topic.topic_qos.get_reference().forward_unregisters.set_value(false);

        DdsRouterConfiguration configuration = echo_pair_configuration();
        configuration.ddspipe_configuration.manual_topics.emplace_back(
            utils::Heritable<ddspipe::core::types::WildcardDdsFilterTopic>::make_heritable(user_topic),
            std::set<ddspipe::core::types::ParticipantId>());

        InspectableDdsRouter router(configuration);

        const auto manual_topics =
                router.configuration().ddspipe_configuration.get_manual_topics(monitor_service_topic);
        ASSERT_EQ(manual_topics.size(), 2u);
        ASSERT_FALSE(manual_topics[0].first->topic_qos.get_reference().forward_unregisters);
        ASSERT_TRUE(manual_topics[1].first->topic_qos.get_reference().forward_unregisters);

        ASSERT_EQ(configuration.ddspipe_configuration.manual_topics.size(), 1u);
    }

    // Specs Topic QoS configured
    {
        ddspipe::core::types::TopicQoS specs_qos;
        specs_qos.history_depth.set_value(42);
        specs_qos.endpoint_profile_name.set_value("specs_profile");
        ddspipe::core::types::TopicQoS::default_topic_qos.set_value(specs_qos);

        InspectableDdsRouter router(echo_pair_configuration());

        // Do not leak the Specs Topic QoS to other tests
        ddspipe::core::types::TopicQoS::default_topic_qos.unset();

        const auto manual_topics =
                router.configuration().ddspipe_configuration.get_manual_topics(monitor_service_topic);
        ASSERT_EQ(manual_topics.size(), 1u);

        const auto& qos = manual_topics[0].first->topic_qos.get_reference();
        ASSERT_TRUE(qos.forward_unregisters.is_set());
        ASSERT_FALSE(qos.history_depth.is_set());
        ASSERT_FALSE(qos.endpoint_profile_name.is_set());
    }
}

int main(
        int argc,
        char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
