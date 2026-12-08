import * as fs from "fs";
import * as path from "path";
import {
  classifySensorTopic,
  formatSensorTopicLabel,
  pickBestDefaultSensorTopic,
  SensorStreamMux,
} from "../../src/remote/index";

describe("SensorStreamMux multi-sensor topic locking & selection", () => {
  test("classifies RGB, Depth, and Lidar topics accurately including /camera_back/color & /camera_back/depth", () => {
    expect(classifySensorTopic("/camera", "gz.msgs.Image")).toBe("rgb");
    expect(classifySensorTopic("/camera_back/color", "gz.msgs.Image")).toBe("rgb");
    expect(classifySensorTopic("/color", "gz.msgs.Image")).toBe("rgb");
    expect(classifySensorTopic("/depth_camera", "gz.msgs.Image")).toBe("depth");
    expect(classifySensorTopic("/camera_back/depth", "gz.msgs.Image")).toBe("depth");
    expect(classifySensorTopic("/depth", "gz.msgs.Image")).toBe("depth");
    expect(classifySensorTopic("/lidar", "gz.msgs.LaserScan")).toBe("lidar");
    expect(classifySensorTopic("/scan_omni", "gz.msgs.LaserScan")).toBe("lidar");
    expect(classifySensorTopic("/scan_back", "gz.msgs.LaserScan")).toBe("lidar");
    expect(classifySensorTopic("/sensor_contact", "gz.msgs.LaserScan")).toBe("lidar");
    expect(classifySensorTopic("/model/tugbot/cmd_vel", "gz.msgs.Twist")).toBeNull();
  });

  test("picks front/canonical/omni default topics over back/rear/contact sensors", () => {
    expect(
      pickBestDefaultSensorTopic("rgb", ["/camera_back/color", "/camera"]),
    ).toBe("/camera");
    expect(
      pickBestDefaultSensorTopic("rgb", ["/camera_back/color", "/camera_front/color"]),
    ).toBe("/camera_front/color");
    expect(
      pickBestDefaultSensorTopic("depth", ["/camera_back/depth", "/depth_camera"]),
    ).toBe("/depth_camera");
    expect(
      pickBestDefaultSensorTopic("lidar", ["/sensor_contact", "/scan_back", "/scan_omni"]),
    ).toBe("/scan_omni");
    expect(
      pickBestDefaultSensorTopic("lidar", ["/scan_back", "/lidar", "/sensor_contact"]),
    ).toBe("/lidar");
  });

  test("locks canvas rendering onto one topic per kind and switches instantaneously on dropdown select", () => {
    const mux = new SensorStreamMux<
      { topic: string; id: string },
      { topic: string; id: string },
      { topic: string; id: string }
    >();

    // Simulate Tugbot's discovered topics arriving in arbitrary order (back before front!)
    mux.registerTopics([
      { topic: "/camera_back/color", msg_type: "gz.msgs.Image", label: "tugbot::camera_back::color" },
      { topic: "/camera", msg_type: "gz.msgs.Image", label: "tugbot::camera_front::color" },
      { topic: "/camera_back/depth", msg_type: "gz.msgs.Image", label: "tugbot::camera_back::depth" },
      { topic: "/depth_camera", msg_type: "gz.msgs.Image", label: "tugbot::camera_front::depth" },
      { topic: "/scan_back", msg_type: "gz.msgs.LaserScan" },
      { topic: "/lidar", msg_type: "gz.msgs.LaserScan" },
      { topic: "/scan_omni", msg_type: "gz.msgs.LaserScan" },
      { topic: "/sensor_contact", msg_type: "gz.msgs.LaserScan" },
    ]);

    expect(mux.getSelectedTopic("rgb")).toBe("/camera");
    expect(mux.getSelectedTopic("depth")).toBe("/depth_camera");
    expect(mux.getSelectedTopic("lidar")).toBe("/lidar");

    // Incoming rear camera frame MUST NOT overwrite front camera canvas!
    const rear1 = mux.ingestFrame("rgb", "/camera_back/color", {
      topic: "/camera_back/color",
      id: "rear-frame-1",
    });
    expect(rear1.shouldRender).toBe(false);
    expect(rear1.selectedTopic).toBe("/camera");

    // Front camera frame DOES render
    const front1 = mux.ingestFrame("rgb", "/camera", {
      topic: "/camera",
      id: "front-frame-1",
    });
    expect(front1.shouldRender).toBe(true);
    expect(front1.frameCountForTopic).toBe(1);

    // Alternating front/rear frames stay strictly locked on front
    const rear2 = mux.ingestFrame("rgb", "/camera_back/color", {
      topic: "/camera_back/color",
      id: "rear-frame-2",
    });
    expect(rear2.shouldRender).toBe(false);
    expect(mux.getSelectedFrame("rgb")?.id).toBe("front-frame-1");

    // Switching dropdown to rear camera immediately returns cached rear-frame-2
    const sw = mux.selectTopic("rgb", "/camera_back/color");
    expect(sw.selectedTopic).toBe("/camera_back/color");
    expect(sw.cachedFrame?.id).toBe("rear-frame-2");
    expect(sw.frameCount).toBe(2);

    // Now front frames do NOT overwrite rear camera canvas!
    const front2 = mux.ingestFrame("rgb", "/camera", {
      topic: "/camera",
      id: "front-frame-2",
    });
    expect(front2.shouldRender).toBe(false);
    expect(mux.getSelectedFrame("rgb")?.id).toBe("rear-frame-2");

    // Reset clears everything cleanly for world switching
    mux.reset();
    expect(mux.getSelectedTopic("rgb")).toBeNull();
    expect(mux.getTopics("rgb")).toHaveLength(0);
  });

  test("formats readable labels from scoped names and deduplicates paired lidar /points topics", () => {
    expect(formatSensorTopicLabel("/camera", "tugbot::camera_front::color")).toBe(
      "camera_front · color",
    );
    expect(formatSensorTopicLabel("/lidar", "tugbot::scan_front::scan_front")).toBe(
      "scan_front",
    );
    expect(formatSensorTopicLabel("/camera_back/color")).toBe("camera_back · color");
    expect(formatSensorTopicLabel("/scan_omni")).toBe("scan_omni");

    // Mobile Robot publishes both /lidar and /lidar/points for one physical sensor:
    // must collapse into 1 choice so single-sensor worlds keep dropdowns hidden!
    const mobileMux = new SensorStreamMux();
    mobileMux.registerTopics([
      { topic: "/rgbd_camera/image", msg_type: "gz.msgs.Image" },
      { topic: "/rgbd_camera/depth_image", msg_type: "gz.msgs.Image" },
      { topic: "/lidar", msg_type: "gz.msgs.LaserScan" },
      { topic: "/lidar/points", msg_type: "gz.msgs.PointCloudPacked" },
    ]);
    expect(mobileMux.getTopics("rgb")).toHaveLength(1);
    expect(mobileMux.getTopics("depth")).toHaveLength(1);
    expect(mobileMux.getTopics("lidar")).toHaveLength(1);
    expect(mobileMux.getSelectedTopic("lidar")).toBe("/lidar");
  });

  test("serverless_gazebo.html includes per-card sensor topic dropdowns", () => {
    const html = fs.readFileSync(
      path.resolve(__dirname, "../../demo/serverless_gazebo.html"),
      "utf8",
    );
    expect(html).toContain('id="sensor-rgb-select"');
    expect(html).toContain('id="sensor-depth-select"');
    expect(html).toContain('id="sensor-lidar-select"');
  });
});
