using System.Collections;
using System.Collections.Generic;
using Newtonsoft.Json.Linq;
using UnityEngine;

public class PitchUI : MonoBehaviour
{
    public float offset;

    // Start is called before the first frame update
    void Start()
    {
        UdpController.inst.ConfigureSubscription("imu/data", "sensor_msgs/msg/Imu");
    }

    // Update is called once per frame
    void Update()
    {
        JObject msg = UdpController.inst.GetLatestMessage("imu/data");
        if(msg != null)
        {
            JObject orientation = (JObject)msg["orientation"];
            Quaternion rotation = new Quaternion(orientation["x"].Value<float>(),
                                                 orientation["y"].Value<float>(),
                                                 orientation["z"].Value<float>(),
                                                 orientation["w"].Value<float>());
            Vector3 angles = this.transform.eulerAngles;
            angles.z = rotation.eulerAngles.x + offset;
            this.transform.eulerAngles = angles;
        }
    }
}
