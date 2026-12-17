// Copyright 2026 Proyectos y Sistemas de Mantenimiento SL (eProsima).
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

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <set>

#include <fastdds/dds/core/detail/DDSReturnCode.hpp>

#include <cpp_utils/Log.hpp>
#include <cpp_utils/testing/gtest_aux.hpp>
#include <cpp_utils/testing/LogChecker.hpp>

#include <ddspipe_core/types/topic/filter/WildcardDdsFilterTopic.hpp>
#include <ddspipe_participants/configuration/SimpleParticipantConfiguration.hpp>

#include <ddsrouter_core/core/DdsRouter.hpp>

#include <test_participants.hpp>

#include <gtest/gtest.h>

using namespace eprosima;
using namespace eprosima::ddspipe;
using namespace eprosima::ddsrouter::core;

namespace test {

constexpr const uint32_t PUBLISHER_DOMAIN = 0;
constexpr const uint32_t SUBSCRIBER_DOMAIN = 1;

//! Maximum number of samples published while waiting for the DDS Router to connect the publisher and the subscriber
constexpr const uint32_t MAX_DISCOVERY_SAMPLES = 100;
constexpr const std::chrono::milliseconds DISCOVERY_SAMPLE_PERIOD(200);
constexpr const std::chrono::seconds SAMPLE_TIMEOUT(10);

/**
 * Create the configuration of a DDS Router with a Simple Participant in the domain of the publisher and another one in
 * the domain of the subscriber, forwarding only the topic under test.
 */
DdsRouterConfiguration dds_test_simple_configuration()
{
    DdsRouterConfiguration configuration;

    core::types::WildcardDdsFilterTopic topic;
    topic.topic_name.set_value(TOPIC_NAME);
    configuration.ddspipe_configuration.allowlist.insert(
        utils::Heritable<core::types::WildcardDdsFilterTopic>::make_heritable(topic));

    auto publisher_side = std::make_shared<participants::SimpleParticipantConfiguration>();
    publisher_side->id = core::types::ParticipantId("participant_publisher_side");
    publisher_side->domain.domain_id = PUBLISHER_DOMAIN;
    configuration.participants_configurations.insert({types::ParticipantKind::simple, publisher_side});

    auto subscriber_side = std::make_shared<participants::SimpleParticipantConfiguration>();
    subscriber_side->id = core::types::ParticipantId("participant_subscriber_side");
    subscriber_side->domain.domain_id = SUBSCRIBER_DOMAIN;
    configuration.participants_configurations.insert({types::ParticipantKind::simple, subscriber_side});

    return configuration;
}

/**
 * Add a manual topic for the topic under test, with forward-unregisters enabled for every participant.
 */
void add_forward_unregisters_manual_topic(
        DdsRouterConfiguration& configuration)
{
    core::types::WildcardDdsFilterTopic topic;
    topic.topic_name.set_value(TOPIC_NAME);
    topic.topic_qos.get_reference().forward_unregisters.set_value(true);
    configuration.ddspipe_configuration.manual_topics.emplace_back(
        utils::Heritable<core::types::WildcardDdsFilterTopic>::make_heritable(topic),
        std::set<core::types::ParticipantId>());
}

/**
 * Test the forwarding of the unregister messages of a keyed topic through a DDS Router.
 *
 * A publisher and a subscriber, in different domains, communicate through a DDS Router. Once a sample reaches the
 * subscriber, the publisher unregisters the instance, and the subscriber checks what it receives:
 * - If the DDS Router must forward a message, the subscriber waits for the sample without data it produces, and
 *   checks its kind through the instance state it leaves. This is reliable because nothing is published afterwards,
 *   and the DDS Router DataWriter is the only writer of the instance, so an unregistration leaves it without writers.
 * - If not, the publisher publishes a last sample, and the subscriber waits for it: as messages are delivered in order,
 *   a forwarded message would have been received before it.
 *
 * @param router_configuration configuration of the DDS Router
 * @param autodispose_unregistered_instances whether the publisher disposes the instance when unregistering it
 * @param expected_disposes number of disposes that the subscriber must receive
 * @param expected_unregistrations number of unregistrations that the subscriber must receive
 */
void test_local_communication_unregister(
        const DdsRouterConfiguration& router_configuration,
        bool autodispose_unregistered_instances,
        uint32_t expected_disposes,
        uint32_t expected_unregistrations)
{
    INSTANTIATE_LOG_TESTER(eprosima::utils::Log::Kind::Error, 0, 0);

    std::atomic<uint32_t> samples_received(0);

    HelloWorldKeyed msg;
    msg.message("Testing DdsRouter forwarding of unregister messages");
    msg.id(1);

    TestSubscriber<HelloWorldKeyed> subscriber(/* keyed */ true, /* reliable */ true);
    ASSERT_TRUE(subscriber.init(SUBSCRIBER_DOMAIN, &msg, &samples_received));

    TestPublisher<HelloWorldKeyed> publisher(/* keyed */ true, autodispose_unregistered_instances);
    ASSERT_TRUE(publisher.init(PUBLISHER_DOMAIN));

    DdsRouter router(router_configuration);
    router.start();

    // Publish until a sample reaches the subscriber, so the DDS Router has discovered both of them
    uint32_t samples_sent = 0;
    bool connected = false;
    while (!connected && samples_sent < MAX_DISCOVERY_SAMPLES)
    {
        msg.index(++samples_sent);
        ASSERT_EQ(publisher.publish(msg), fastdds::dds::RETCODE_OK);
        connected = subscriber.wait_sample(samples_sent, DISCOVERY_SAMPLE_PERIOD);
    }
    ASSERT_TRUE(connected);

    ASSERT_EQ(publisher.unregister_key(msg), fastdds::dds::RETCODE_OK);

    const uint32_t expected_samples_without_data = expected_disposes + expected_unregistrations;
    if (expected_samples_without_data == 0)
    {
        // Nothing must be forwarded: wait for a last sample, received after anything forwarded before it
        msg.index(++samples_sent);
        ASSERT_EQ(publisher.publish(msg), fastdds::dds::RETCODE_OK);
        ASSERT_TRUE(subscriber.wait_sample(samples_sent, SAMPLE_TIMEOUT));
    }
    else
    {
        // Wait for the forwarded messages
        ASSERT_TRUE(subscriber.wait_samples_without_data(expected_samples_without_data, SAMPLE_TIMEOUT));
    }

    ASSERT_EQ(subscriber.n_samples_without_data(), expected_samples_without_data);
    ASSERT_EQ(subscriber.n_disposed(), expected_disposes);
    ASSERT_EQ(subscriber.n_unregistered(), expected_unregistrations);

    router.stop();
}

} /* namespace test */

/**
 * Test that, by default, the unregister messages are not forwarded.
 */
TEST(DDSTestLocalForwardUnregisters, unregister_not_forwarded_by_default)
{
    test::test_local_communication_unregister(
        test::dds_test_simple_configuration(),
        /* autodispose_unregistered_instances */ false,
        /* expected_disposes */ 0,
        /* expected_unregistrations */ 0);
}

/**
 * Test that, by default, a dispose plus unregister message is forwarded as a dispose.
 *
 * NOTE: the SampleInfo does not expose the kind of the change, and both a dispose and a dispose plus unregister leave
 * the instance disposed, so this only checks that the dispose is not dropped.
 */
TEST(DDSTestLocalForwardUnregisters, dispose_unregister_forwarded_as_dispose_by_default)
{
    test::test_local_communication_unregister(
        test::dds_test_simple_configuration(),
        /* autodispose_unregistered_instances */ true,
        /* expected_disposes */ 1,
        /* expected_unregistrations */ 0);
}

/**
 * Test that the unregister messages are forwarded when forward-unregisters is enabled.
 */
TEST(DDSTestLocalForwardUnregisters, unregister_forwarded_with_manual_topic)
{
    DdsRouterConfiguration configuration = test::dds_test_simple_configuration();
    test::add_forward_unregisters_manual_topic(configuration);

    test::test_local_communication_unregister(
        configuration,
        /* autodispose_unregistered_instances */ false,
        /* expected_disposes */ 0,
        /* expected_unregistrations */ 1);
}

int main(
        int argc,
        char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
