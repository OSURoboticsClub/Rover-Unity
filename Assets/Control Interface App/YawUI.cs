using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.UI;
using Newtonsoft.Json.Linq;

public class YawUI : MonoBehaviour
{
    // how many degrees to offset the yaw by (mostly if a camera is at a weird angle and needs to be adjusted for)
    public float offset;

    private float degrees;

    void Start()
    {
        UdpController.inst.ConfigureSubscription("imu/heading", "std_msgs/msg/Float32");
    }

    void Update()
    {
        JObject msg = UdpController.inst.GetLatestMessage("imu/heading");
        if(msg != null)
        {
            degrees = (float)msg["data"]["data"];

            Vector3 angles = this.transform.eulerAngles; 
            angles.z = degrees + offset;
            this.transform.eulerAngles = angles; 
        }
    }
}