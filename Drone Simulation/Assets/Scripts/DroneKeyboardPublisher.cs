using RosMessageTypes.Geometry;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

// <chatgpt>
/// <summary>
/// Converts held keyboard keys into normalized movement commands for ROS or direct local control.
/// </summary>
public class DroneKeyboardPublisher : MonoBehaviour {
    // </chatgpt>

    [SerializeField] private string cmdKeyboardTopic = "/drone/cmd_keyboard_vel";
    [SerializeField] private DroneFlightController controller;

    private ROSConnection ros;

    // <chatgpt>
    /// <summary>
    /// Registers the keyboard command topic when ROS is enabled at startup.
    /// </summary>
    private void Start() {
        // </chatgpt>
        // <chatgpt>
        // Review: ROS registration happens only at startup; changing UseROS at runtime
        // from false to true would leave ros uninitialized. The flight controller also
        // subscribes only at startup. Keep this setting fixed until mode switching is implemented.
        // </chatgpt>
        if (Manager.Instance.UseROS) {
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<TwistMsg>(cmdKeyboardTopic);
        }
    }

    // <chatgpt>
    /// <summary>
    /// Reads the movement keys and sends one command per physics update.
    /// Opposing keys on the same axis are resolved by the last assignment.
    /// </summary>
    private void FixedUpdate() {
        // </chatgpt>
        TwistMsg message = new TwistMsg();

        // Forward / backward
        if (Input.GetKey(KeyCode.W)) {
            message.linear.x = 1.0;
        }

        if (Input.GetKey(KeyCode.S)) {
            message.linear.x = -1.0;
        }

        // Left / right
        if (Input.GetKey(KeyCode.A)) {
            message.linear.y = 1.0;
        }

        if (Input.GetKey(KeyCode.D)) {
            message.linear.y = -1.0;
        }

        // Up / down
        if (Input.GetKey(KeyCode.Space)) {
            message.linear.z = 1.0;
        }

        if (Input.GetKey(KeyCode.LeftControl)) {
            message.linear.z = -1.0;
        }

        // Yaw left / right
        if (Input.GetKey(KeyCode.Q)) {
            message.angular.z = 1.0;
        }

        if (Input.GetKey(KeyCode.E)) {
            message.angular.z = -1.0;
        }

        // <chatgpt>
        // Review: this publishes a zero command even when no key is pressed.
        // If keyboard_bridge and an autonomous controller both publish /drone/cmd_vel,
        // their commands can overwrite each other. Choose an explicit control mode or
        // command arbiter before running both together; do not simply suppress zeros,
        // because releasing the keys must also stop manual movement.
        // </chatgpt>
        if (Manager.Instance.UseROS) {
            ros.Publish(cmdKeyboardTopic, message);
        } else {
            controller.ReceiveCommand(message);
        }
    }
}
