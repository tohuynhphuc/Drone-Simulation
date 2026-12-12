using System.IO;
using UnityEngine;

[System.Serializable]
public class ROSTopics
{

    public string commandVelocity;
    public string dronePose;
    public string movementGoal;

    private void Awake()
    {
        string path = Path.GetFullPath(
            Path.Combine(Application.dataPath, "..", "..", "ros_topics.json")
        );
        string json = File.ReadAllText(path);

        ROSTopics topics = JsonUtility.FromJson<ROSTopics>(json);
    }

}
