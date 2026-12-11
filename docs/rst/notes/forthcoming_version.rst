.. add orphan tag when new info added to this file

:orphan:

###################
Forthcoming Version
###################

Next release will include the following **features**:

* Add the ``endpoint-qos-mode`` tag to the XML Participant to choose how a matching XML endpoint profile is applied
  (see :ref:`Endpoint QoS mode <user_manual_participants_xml_endpoint_qos_mode>`).
  By default (``xml-overridable``), the profile is used as base and its durability, reliability, ownership and history
  are taken from the YAML configuration or from the discovered remote endpoints; ``xml-standalone`` applies the profile
  as is; ``disabled`` does not look up any XML endpoint profile.
* Forward only the dispose messages of keyed topics by default, so the *DDS Router* keeps the samples of instances
  whose original writers are gone.
  The new :ref:`Topic QoS <user_manual_configuration_topic_qos>`
  :ref:`forward-unregisters <user_manual_configuration_forward_unregisters>` makes the unregister messages be forwarded
  too.
