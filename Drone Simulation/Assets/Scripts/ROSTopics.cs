using System;
using System.Collections.Generic;
using System.IO;
using System.Text.RegularExpressions;
using UnityEngine;

public static class ROSTopics {

    [Serializable]
    private class TopicData {
        public string map;
        public string dronePose;
        public string navigationGoal;
        public string movementGoal;
        public string keyboardVelocity;
        public string commandVelocity;
        public string astarPath;
        public string rrtPath;
        public string arrived;
        public string pathDone;
        public string obstacleScan;
        public string rvizGoal;
    }

    private static TopicData topics;

    public static string Map => Topics.map;
    public static string DronePose => Topics.dronePose;
    public static string NavigationGoal => Topics.navigationGoal;
    public static string MovementGoal => Topics.movementGoal;
    public static string KeyboardVelocity => Topics.keyboardVelocity;
    public static string CommandVelocity => Topics.commandVelocity;
    public static string AstarPath => Topics.astarPath;
    public static string RrtPath => Topics.rrtPath;
    public static string Arrived => Topics.arrived;
    public static string PathDone => Topics.pathDone;
    public static string ObstacleScan => Topics.obstacleScan;
    public static string RvizGoal => Topics.rvizGoal;

    private static TopicData Topics {
        get {
            if (topics == null) {
                topics = Load();
            }
            return topics;
        }
    }

    // Also reset when entering Play Mode with domain reload disabled.
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
    private static void Reset() {
        topics = null;
    }

    private static TopicData Load() {
        string path = Environment.GetEnvironmentVariable("ROS_TOPICS_FILE");
        if (string.IsNullOrWhiteSpace(path)) {
            path = Path.Combine(Application.dataPath, "..", "..", "ros_topics.json");
        }
        path = Path.GetFullPath(path);

        TopicData data = JsonUtility.FromJson<TopicData>(File.ReadAllText(path));
        if (data == null) {
            throw new InvalidDataException("Invalid ROS topic configuration: " + path);
        }

        HashSet<string> names = new HashSet<string>();
        ValidateTopic("map", data.map, names);
        ValidateTopic("dronePose", data.dronePose, names);
        ValidateTopic("navigationGoal", data.navigationGoal, names);
        ValidateTopic("movementGoal", data.movementGoal, names);
        ValidateTopic("keyboardVelocity", data.keyboardVelocity, names);
        ValidateTopic("commandVelocity", data.commandVelocity, names);
        ValidateTopic("astarPath", data.astarPath, names);
        ValidateTopic("rrtPath", data.rrtPath, names);
        ValidateTopic("arrived", data.arrived, names);
        ValidateTopic("pathDone", data.pathDone, names);
        ValidateTopic("obstacleScan", data.obstacleScan, names);
        ValidateTopic("rvizGoal", data.rvizGoal, names);
        return data;
    }

    private static void ValidateTopic(string key, string value, HashSet<string> names) {
        if (string.IsNullOrEmpty(value) || !Regex.IsMatch(value, @"^/[A-Za-z0-9_]+(/[A-Za-z0-9_]+)*\z")) {
            throw new InvalidDataException("Invalid or missing ROS topic: " + key);
        }
        if (!names.Add(value)) {
            throw new InvalidDataException("Duplicate ROS topic: " + value);
        }
    }
}
