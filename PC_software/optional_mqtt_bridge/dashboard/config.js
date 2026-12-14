// Must match logger/bridge_config.json on the lab laptop. Public brokers, no login:
// the topic root is obscure, not secret. Add ?root=<other root> to the page URL to view a test topic.
window.DASH_CONFIG = {
  root: "fyrp-<your-topic-root>/rig1",  // copy topic_root from optional_mqtt_bridge/bridge_config.json
  brokers: [
    { name: "EMQX", url: "wss://broker.emqx.io:8084/mqtt" },
    { name: "HiveMQ", url: "wss://broker.hivemq.com:8884/mqtt" }
  ]
};
