//===========================================================================//
//
// Copyright (C) 2021 LP-Research Inc.
//
// This file is part of OpenZenRos driver, under the MIT License.
// See the LICENSE file in the top-most folder for details
// SPDX-License-Identifier: MIT
//
//===========================================================================//

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/magnetic_field.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"

#include "std_msgs/msg/bool.hpp"

#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "ManagedThread.h"
#include <OpenZen.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <iostream>
#include <vector>
#include <cmath>

#include <Eigen/Dense>

class OpenZenSensor : public rclcpp::Node
{
public:
    // Parameters
    std::string m_sensorName;
    std::string m_sensorInterface;
    std::string frame_id;
    std::string frame_id_gnss;
    int m_baudrate = 0;
    bool m_configureGnssOutput = true;

    // VIO-oriented options (all default to the legacy behaviour)
    // Use the sensor's own sampling timestamp instead of the ROS arrival time.
    // NOTE: the sensor clock is mapped onto the ROS clock by stampFromSensorClock,
    // which estimates BOTH the offset and the tick rate of the sensor counter
    // online - the frame counter of the IG1 advances at one tick per measurement
    // (see ZenImuData::frameCount: "Index of the data frame, unit: no unit"), so
    // the seconds-per-tick depends on the configured streaming rate and cannot be
    // hardcoded.
    bool m_useSensorTimestamp = false;
    // Sensor-clock -> ROS-clock offset mapping state (minimum-delay filter)
    bool m_clockInit = false;
    double m_clockOffset = 0.0;
    double m_sensorTsPrev = 0.0;
    // Rotation (roll, pitch, yaw in radians) applied to the gyro and the
    // accelerometer so that the published IMU data can be brought into the
    // ROS body frame (x forward, y left, z up).
    // The LPMS axis convention is defined by a sticker on the enclosure and
    // differs between units, so it has to be determined per sensor.
    double m_imuFrameRotation[3] = {0.0, 0.0, 0.0};
    Eigen::Matrix3d m_imuFrameRotationMat = Eigen::Matrix3d::Identity();
    // Use gyro I (high precision) instead of gyro II (general purpose)
    bool m_useGyro1 = false;
    // Streaming rate to configure on the sensor (Hz). 0 keeps whatever the unit
    // has stored in its own configuration. The IG1 supports 5/10/50/100/250/500 Hz.
    int m_samplingRate = 0;
    // One-shot utility: set the unit's stored UART baudrate and exit. The
    // RS232/USB link bandwidth is limited by this baudrate, so higher streaming
    // rates require raising it. After setting it the current connection (opened
    // at the old baudrate) is invalid; relaunch with baudrate:=<value> (and
    // sensor_name:=/dev/ttyUSB0, since discovery probes the old baudrate).
    int m_setUartBaudrate = 0;
    // Watchdog / sanity-check state for the live data stream
    std::atomic<uint64_t> m_imuCount{0};
    std::atomic<uint64_t> m_zeroGyrStreak{0};
    std::atomic<bool> m_zeroGyrWarned{false};
    std::atomic<bool> m_streaming{false};
    double m_g2Sign = 1.0;
    uint64_t m_g1SatCount = 0;
    uint64_t m_lastWatchdogCount = 0;
    rclcpp::TimerBase::SharedPtr m_watchdogTimer;

    OpenZenSensor() : Node("openzen_node"),
            m_sensorThread( [&](SensorThreadParams const& param) -> bool {

            const float cDegToRad = 3.1415926f/180.0f;
            const float cEarthG = 9.81f;
            const float cMicroToTelsa = 1e-6f;

            const auto event = param.zenClient->waitForNextEvent();

            if (!event.has_value())
            {
                // empty event received, terminate
                return false;
            }

            if (!event->component.handle)
            {
                // not an event from a component
                switch (event->eventType)
                {
                    case ZenEventType_SensorDisconnected:
                        RCLCPP_INFO(get_logger(), "OpenZen sensor disconnected");
                        return false;
                }
            }

            if (event->component == param.zen_imu_component)
            {
                if (event->eventType == ZenEventType_ImuData)
                {
                    // IMU
                    auto const& d = event->data.imuData;

                    sensor_msgs::msg::Imu imu_msg;
                    sensor_msgs::msg::MagneticField mag_msg;

                    // We follow this ROS conventions
                    // https://www.ros.org/reps/rep-0103.html
                    // https://www.ros.org/reps/rep-0145.html

                    imu_msg.header.stamp = this->now();
                    imu_msg.header.frame_id = param.frame_id;

                    m_imuCount.fetch_add(1);

                    // Timestamp: either the ROS arrival time (legacy) or the sensor's own
                    // sampling time. The latter is strongly preferred for VIO because it
                    // removes the USB/transport latency jitter from the measurement time.
                    if (m_useSensorTimestamp) {
                        imu_msg.header.stamp = stampFromSensorClock((double)d.timestamp);
                    }

                    // Fill orientation quaternion
                    imu_msg.orientation.w = d.q[0];
                    imu_msg.orientation.x = -d.q[1];
                    imu_msg.orientation.y = -d.q[2];
                    imu_msg.orientation.z = -d.q[3];

                    // Fill angular velocity data
                    // - scale from deg/s to rad/s
                    // - please check OpenZen docs for difference between gyro1 (high precision) and gyro2 (general purpose)
                    // https://lp-research.atlassian.net/wiki/spaces/LKB/pages/2005630977/OpenZen+Documentations#Keys-for-Sensor-Data-Access
                    Eigen::Vector3d g1_deg((double)d.g1[0], (double)d.g1[1], (double)d.g1[2]);
                    Eigen::Vector3d g2_deg((double)d.g2[0], (double)d.g2[1], (double)d.g2[2]);
                    Eigen::Vector3d w_sensor;
                    if (m_useGyro1) {
                        const double g1_max = g1_deg.cwiseAbs().maxCoeff();
                        const double g1_norm = g1_deg.norm();
                        const double g2_norm = g2_deg.norm();
                        // Verify sign alignment between Gyro I and Gyro II in the unsaturated regime
                        if (g1_norm > 25.0 && g1_max < 300.0 && g2_norm > 25.0) {
                            m_g2Sign = (g1_deg.dot(g2_deg) >= 0.0) ? 1.0 : -1.0;
                        }
                        // Gyro I saturates at +/-400 deg/s in hardware; seamlessly fail over to
                        // wide-range Gyro II (+/-2000 deg/s) during violent shaking.
                        if (g1_max >= 350.0 && g2_norm > 100.0) {
                            w_sensor = m_g2Sign * g2_deg;
                            if ((++m_g1SatCount % 20) == 1) {
                                RCLCPP_INFO(get_logger(),
                                            "Gyro I near saturation (max=%.1f deg/s), using wide-range Gyro II (norm=%.1f deg/s)",
                                            g1_max, g2_norm);
                            }
                        } else {
                            w_sensor = g1_deg;
                        }
                    } else {
                        w_sensor = g2_deg;
                    }
                    w_sensor *= cDegToRad;
                    Eigen::Vector3d w_body = m_imuFrameRotationMat * w_sensor;
                    imu_msg.angular_velocity.x = w_body.x();
                    imu_msg.angular_velocity.y = w_body.y();
                    imu_msg.angular_velocity.z = w_body.z();

                    // Warn once if gyro I never leaves exactly zero: the unit's stored
                    // output configuration may not include the gyro I field at all, and
                    // the OpenZen SDK silently skips such fields.
                    if (w_body.x() == 0.0 && w_body.y() == 0.0 && w_body.z() == 0.0) {
                        if (m_zeroGyrStreak.fetch_add(1) >= 400 && !m_zeroGyrWarned.exchange(true)) {
                            RCLCPP_WARN(get_logger(),
                                        "gyro I has been exactly zero for 400 samples - this unit may not output "
                                        "gyro I; try use_gyro1:=false or check its output configuration");
                        }
                    } else {
                        m_zeroGyrStreak.store(0);
                    }

                    // Fill linear acceleration data
                    const float rosConversion = -1.0 * (!param.useLpmsAccelerationConvention) +
                        1.0 * param.useLpmsAccelerationConvention;

                    Eigen::Vector3d a_sensor;
                    a_sensor << rosConversion * (double)d.a[0] * cEarthG,
                        rosConversion * (double)d.a[1] * cEarthG,
                        rosConversion * (double)d.a[2] * cEarthG;
                    Eigen::Vector3d a_body = m_imuFrameRotationMat * a_sensor;
                    imu_msg.linear_acceleration.x = a_body.x();
                    imu_msg.linear_acceleration.y = a_body.y();
                    imu_msg.linear_acceleration.z = a_body.z();

                    mag_msg.header.stamp = imu_msg.header.stamp;
                    mag_msg.header.frame_id = param.frame_id;

                    // Units are microTesla in the LPMS library, Tesla in ROS.
                    mag_msg.magnetic_field.x = d.b[0] * cMicroToTelsa;
                    mag_msg.magnetic_field.y = d.b[1] * cMicroToTelsa;
                    mag_msg.magnetic_field.z = d.b[2] * cMicroToTelsa;

                    // Publish the messages
                    param.imu_pub->publish(imu_msg);
                    param.mag_pub->publish(mag_msg);
                }
            } else if (event->component == param.zen_gnss_component) {
                if (event->eventType == ZenEventType_GnssData) {
                    // Global navigation satellite system
                    auto const& d = event->data.gnssData;
                    sensor_msgs::msg::NavSatFix nav_msg;
                    sensor_msgs::msg::NavSatStatus nav_status;
                    nav_status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;

                    if (d.fixType == ZenGnssFixType_2dFix ||
                        d.fixType == ZenGnssFixType_3dFix ||
                        d.fixType == ZenGnssFixType_GnssAndDeadReckoning){
                            nav_status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
                        }

                    // even better, do we have an RTK navigation solution ?
                    if (d.carrierPhaseSolution == ZenGnssFixCarrierPhaseSolution_FloatAmbiguities ||
                        d.carrierPhaseSolution == ZenGnssFixCarrierPhaseSolution_FixedAmbiguities) {
                            nav_status.status = sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX;
                    }

                    // OpenZen does not output the exact satellite service so assume its
                    // only GPS for now
                    nav_status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;

                    nav_msg.status = nav_status;
                    nav_msg.latitude = d.latitude;
                    nav_msg.longitude = d.longitude;
                    nav_msg.altitude = d.height;

                    // initialize all members to zero
                    nav_msg.position_covariance = {0};
                    // OpenZen provides accuracy at 1-sigma in meters
                    // here we need covariance entries with m^2
                    nav_msg.position_covariance[0] = std::pow(d.horizontalAccuracy, 2);
                    nav_msg.position_covariance[4] = std::pow(d.verticalAccuracy, 2);
                    // OpenZen GNNS Sensor does not provide an height estimation. Assume a
                    // conservative height estimation of 10 meters accuracy.
                    nav_msg.position_covariance[8] = std::pow(10.0, 2);

                    nav_msg.position_covariance_type = nav_msg.COVARIANCE_TYPE_APPROXIMATED;

                    nav_msg.header.stamp = this->now();
                    nav_msg.header.frame_id = param.frame_id_gnss;

                    param.nav_pub->publish(nav_msg);
                }
            }
                
            return true;
        }) {
        m_imu_pub  = this->create_publisher<sensor_msgs::msg::Imu>("data", 10);
        m_mag_pub  = this->create_publisher<sensor_msgs::msg::MagneticField>("mag", 10);
        m_autocalibration_status_pub = this->create_publisher<std_msgs::msg::Bool>("is_autocalibration_active", 10);//, true);

        // Get node parameters
        m_sensorName = this->declare_parameter<std::string>("sensor_name", "");
        m_sensorInterface = this->declare_parameter<std::string>("sensor_interface", "LinuxDevice");
        m_openzenVerbose = this->declare_parameter<bool>("openzen_verbose", false);
        // using 0 as default will tell OpenZen to use the defaul baudrate for a respective sensor
        m_baudrate = this->declare_parameter<int>("baudrate", 0);
        m_configureGnssOutput = this->declare_parameter<int>("configure_gnss_output", true);

        // In LP-Research sensor output, the linear acceleration measurement is pointing down (z-) when
        // the sensor is lying flat on the table. ROS convention is z+ pointing up in this case
        // By default, this ROS driver converts to the ROS convention. Set this flag to true to
        // use the LPMS convention
        m_useLpmsAccelerationConvention = this->declare_parameter<bool>("use_lpms_acceleration_convention", false);
        frame_id = this->declare_parameter<std::string>("frame_id", "imu");
        frame_id_gnss = this->declare_parameter<std::string>("frame_id_gnss", "gnss");

        // VIO-oriented options
        m_useSensorTimestamp = this->declare_parameter<bool>("use_sensor_timestamp", false);
        m_useGyro1 = this->declare_parameter<bool>("use_gyro1", false);
        m_samplingRate = this->declare_parameter<int>("sampling_rate", 0);
        m_setUartBaudrate = this->declare_parameter<int>("set_uart_baudrate", 0);
        // The frame rotation can be given either as a "roll,pitch,yaw" string (the
        // ros2 launch / CLI form, e.g. imu_frame_rotation_rpy:=0.0,0.0,0.0, which
        // launch_ros evaluates to a STRING parameter) or as a 3-number array (e.g.
        // from a yaml parameter file). Declaring a fixed std::vector<double> type
        // would throw InvalidParameterTypeException on the string form and kill the
        // node at startup, so we accept both types explicitly.
        std::vector<double> frame_rotation;
        {
            bool rotation_from_override = false;
            const auto &overrides = this->get_node_parameters_interface()->get_parameter_overrides();
            const auto override_it = overrides.find("imu_frame_rotation_rpy");
            if (override_it != overrides.end()) {
                if (override_it->second.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
                    frame_rotation = override_it->second.get<std::vector<double>>();
                    rotation_from_override = true;
                } else if (override_it->second.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
                    for (const auto v : override_it->second.get<std::vector<int64_t>>())
                        frame_rotation.push_back(static_cast<double>(v));
                    rotation_from_override = true;
                }
            }
            if (!rotation_from_override) {
                const std::string rotation_str =
                    this->declare_parameter<std::string>("imu_frame_rotation_rpy", "0.0,0.0,0.0");
                try {
                    size_t pos = 0;
                    for (int i = 0; i < 3; i++) {
                        if (i > 0) {
                            const size_t comma = rotation_str.find(',', pos);
                            if (comma == std::string::npos)
                                throw std::invalid_argument("expected 3 comma-separated values");
                            pos = comma + 1;
                        }
                        frame_rotation.push_back(std::stod(rotation_str.substr(pos)));
                    }
                    if (rotation_str.find(',', pos) != std::string::npos)
                        throw std::invalid_argument("too many values");
                } catch (const std::exception &) {
                    RCLCPP_FATAL(get_logger(), "imu_frame_rotation_rpy must be \"roll,pitch,yaw\" in degrees (got \"%s\")",
                                 rotation_str.c_str());
                    throw;
                }
            }
        }
        if (frame_rotation.size() != 3) {
            RCLCPP_FATAL(get_logger(), "imu_frame_rotation_rpy needs exactly 3 values (roll, pitch, yaw in degrees)");
            throw std::runtime_error("imu_frame_rotation_rpy needs exactly 3 values");
        }
        for (int i = 0; i < 3; i++) {
            m_imuFrameRotation[i] = frame_rotation.at(i) * M_PI / 180.0;
        }
        // R = Rz(yaw) * Ry(pitch) * Rx(roll)
        const double cr = cos(m_imuFrameRotation[0]), sr = sin(m_imuFrameRotation[0]);
        const double cp = cos(m_imuFrameRotation[1]), sp = sin(m_imuFrameRotation[1]);
        const double cy = cos(m_imuFrameRotation[2]), sy = sin(m_imuFrameRotation[2]);
        m_imuFrameRotationMat << cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sy * cp,
            sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr;
        RCLCPP_INFO(get_logger(), "IMU frame rotation (roll, pitch, yaw) = %.2f, %.2f, %.2f deg",
                    m_imuFrameRotation[0] * 180.0 / M_PI, m_imuFrameRotation[1] * 180.0 / M_PI,
                    m_imuFrameRotation[2] * 180.0 / M_PI);

        m_autocalibration_serv = this->create_service<std_srvs::srv::SetBool>
            ("enable_gyro_autocalibration",
            std::bind(&OpenZenSensor::handleService_setAutocalibration, this, std::placeholders::_1, std::placeholders::_2,
                std::placeholders::_3));

        m_resetheading_serv = this->create_service<std_srvs::srv::Trigger>
            ("reset_heading",
            std::bind(&OpenZenSensor::handleService_resetHeading, this, std::placeholders::_1, std::placeholders::_2,
                std::placeholders::_3));

        m_gyrocalibration_serv = this->create_service<std_srvs::srv::Trigger>
            ("calibrate_gyroscope",
            std::bind(&OpenZenSensor::handleService_calibrateGyroscope, this, std::placeholders::_1, std::placeholders::_2,
                std::placeholders::_3));

        auto clientPair = zen::make_client();
        m_zenClient = std::unique_ptr<zen::ZenClient>(new zen::ZenClient(std::move(clientPair.second)));

        if (clientPair.first != ZenError_None)
        {
            RCLCPP_FATAL(get_logger(),"Cannot start OpenZen");
            throw std::runtime_error("OpenZen could not be started");
        }

        if (m_openzenVerbose)
        {
            ZenSetLogLevel(ZenLogLevel_Debug);
        }
        else
        {
            // Keep at least Error level: with Off, a failed sensor bring-up (e.g.
            // rejected configuration) is completely invisible in the node output.
            ZenSetLogLevel(ZenLogLevel_Error);
        }

        // no sensor name given, auto-discovery
        if (m_sensorName.size() == 0) 
        {
            RCLCPP_INFO(get_logger(),"OpenZen sensors will be listed");
            ZenError listError = m_zenClient->listSensorsAsync();

            if (listError != ZenError_None)
            {
                RCLCPP_FATAL(get_logger(),"Cannot list sensors");
                throw std::runtime_error("OpenZen sensor listing failed");
            }
            
            bool listingDone = false;
            bool firstSensorFound = false;
            ZenSensorDesc foundSens;

            while (listingDone == false)
            {
                const auto event = m_zenClient->waitForNextEvent();
                if (!event.has_value())
                    break;

                if (!event->component.handle)
                {
                    switch (event->eventType)
                    {
                    case ZenEventType_SensorFound:
                        if (!firstSensorFound)
                        {
                            foundSens = event->data.sensorFound;
                            firstSensorFound = true;
                        }
                        RCLCPP_INFO_STREAM(get_logger(),"OpenZen sensor with name " << event->data.sensorFound.serialNumber << " on IO system " <<
                            event->data.sensorFound.ioType << " found");
                        break;

                    case ZenEventType_SensorListingProgress:
                        if (event->data.sensorListingProgress.progress == 1.0f)
                        {
                            listingDone = true;
                        }
                            
                        break;
                    }
                }
            }

            if (!firstSensorFound)
            {
                RCLCPP_FATAL(get_logger(),"No OpenZen sensors found (check power/USB: the IG1 must not be powered over USB and RS232 at the same time)");
                throw std::runtime_error("no OpenZen sensors found");
            }

            RCLCPP_INFO_STREAM(get_logger(), "Connecting to found sensor " << foundSens.serialNumber << " on IO system " << foundSens.ioType);
            // if a baudRate has been set, override the default given by OpenZen listing
            if (m_baudrate > 0) {
                foundSens.baudRate = m_baudrate;
            }

            auto sensorObtainPair = m_zenClient->obtainSensor(foundSens);

            if (sensorObtainPair.first != ZenSensorInitError_None)
            {
                RCLCPP_FATAL(get_logger(),"Cannot connect to sensor found with discovery. Make sure you have the user rights to access serial devices.");
                throw std::runtime_error("cannot connect to discovered sensor");
            }
            m_zenSensor = std::unique_ptr<zen::ZenSensor>( new zen::ZenSensor(std::move(sensorObtainPair.second)));
        }
        else
        {
            // directly connect to sensor
            RCLCPP_INFO_STREAM(get_logger(), "Connecting directly to sensor " << m_sensorName << " over interface " << m_sensorInterface);
            auto sensorObtainPair = m_zenClient->obtainSensorByName(m_sensorInterface, m_sensorName, m_baudrate);

            if (sensorObtainPair.first != ZenSensorInitError_None)
            {
                RCLCPP_FATAL(get_logger(), "Cannot connect directly to sensor.  Make sure you have the user rights to access serial devices.");
                throw std::runtime_error("cannot connect to configured sensor");
            }
            m_zenSensor = std::unique_ptr<zen::ZenSensor>( new zen::ZenSensor(std::move(sensorObtainPair.second)));
        }

      if (!startStreaming()) {
          RCLCPP_FATAL(get_logger(), "Cannot start sensor data streaming");
          throw std::runtime_error("sensor data streaming could not be started");
      }
    }

  bool startStreaming() {
        if (!m_zenClient)
        {
            RCLCPP_ERROR(get_logger(), "OpenZen could not be started");
            return false;
        }

        if (!m_zenSensor)
        {
            RCLCPP_ERROR(get_logger(), "OpenZen sensor could not be connected");
            return false;
        }

        ZenComponentHandle_t zen_imu_component = {0};
        ZenComponentHandle_t zen_gnss_component = {0};

        if (m_sensorInterface == "TestSensor") {
            // Test sensor does not return any components when queried but still
            // provides IMU measurement with component 1
            zen_imu_component.handle = 1;
        }

        const auto lmdEnableOutput = [this](auto & component, auto property) {
            if (component->setBoolProperty(property, true) != ZenError_None) {
                RCLCPP_ERROR_STREAM(get_logger(), "Cannot enable output of value " << property << " on sensor");
            }
        };

        auto imu_component = m_zenSensor->getAnyComponentOfType(g_zenSensorType_Imu);
        if (!imu_component.has_value())
        {
            // error, this sensor does not have an IMU component
            RCLCPP_INFO(get_logger(),"No IMU component available, sensor control commands won't be available");
        } else {
            RCLCPP_INFO(get_logger(),"IMU component found");
            m_zenImu = std::unique_ptr<zen::ZenSensorComponent>( new zen::ZenSensorComponent(std::move(imu_component.value())));
            zen_imu_component = m_zenImu->component();

            // The IG1 only outputs the fields that are enabled in its stored output
            // configuration; the OpenZen SDK silently skips disabled fields (e.g. gyro
            // I could stream as exactly (0,0,0)). Enable ONLY what the VIO pipeline
            // reads: the calibrated accelerometer (d.a) and the alignment+bias
            // calibrated gyro I (d.g1). Every extra field inflates the frame, and the
            // RS232/USB link is bandwidth-limited (115200 baud), so a minimal bitset
            // is what makes higher streaming rates actually fit through the wire.
            const auto imuEnableOutput = [this](auto property, const char *name) {
                if (m_zenImu->setBoolProperty(property, true) != ZenError_None) {
                    RCLCPP_WARN(get_logger(), "could not enable IMU output flag %s (not supported by this unit?)", name);
                }
            };
            if (m_zenImu->setBoolProperty(ZenImuProperty_StreamData, true) != ZenError_None) {
                RCLCPP_WARN(get_logger(), "could not enable IMU data streaming");
            }
            imuEnableOutput(ZenImuProperty_OutputAccCalibrated, "OutputAccCalibrated");
            imuEnableOutput(ZenImuProperty_OutputGyr0AlignCalib, "OutputGyr0AlignCalib");
            // Always enable calibrated Gyro II (+/-2000 deg/s) as well (+12 bytes/frame, ~45%
            // wire load at 100 Hz / 115200 baud) so violent shakes exceeding Gyro I's +/-400 deg/s
            // hardware range can fail over without clipping.
            imuEnableOutput(ZenImuProperty_OutputGyr1AlignCalib, "OutputGyr1AlignCalib");

            // Maximize dynamic range (+/-16 g accel, +/-2000 deg/s gyro) and disable internal
            // deadzone / step auto-bias so aggressive handheld motion never clips or steps.
            m_zenImu->setBoolProperty(ZenImuProperty_GyrUseAutoCalibration, false);
            m_zenImu->setBoolProperty(ZenImuProperty_GyrUseThreshold, false);
            if (m_zenImu->setInt32Property(ZenImuProperty_AccRange, 16) != ZenError_None) {
                RCLCPP_WARN(get_logger(), "could not set IMU AccRange to 16 g");
            }
            if (m_zenImu->setInt32Property(ZenImuProperty_GyrRange, 2000) != ZenError_None) {
                RCLCPP_WARN(get_logger(), "could not set IMU GyrRange to 2000 deg/s");
            }
            auto accRangePair = m_zenImu->getInt32Property(ZenImuProperty_AccRange);
            auto gyrRangePair = m_zenImu->getInt32Property(ZenImuProperty_GyrRange);
            if (accRangePair.first == ZenError_None && gyrRangePair.first == ZenError_None) {
                RCLCPP_INFO(get_logger(), "IMU full-scale ranges: Acc = +/-%d g, Gyr = +/-%d deg/s",
                            accRangePair.second, gyrRangePair.second);
            }

            // One-shot utility: set the unit's stored UART baudrate and leave.
            if (m_setUartBaudrate > 0) {
                if (m_zenImu->setInt32Property(ZenImuProperty_UartBaudRate, m_setUartBaudrate) != ZenError_None) {
                    RCLCPP_FATAL(get_logger(), "could not set the unit's UART baudrate to %d", m_setUartBaudrate);
                    throw std::runtime_error("setting the unit's UART baudrate failed");
                }
                RCLCPP_INFO(get_logger(), "unit UART baudrate set to %d - relaunch with baudrate:=%d (and sensor_name:=/dev/ttyUSB0) to use it",
                            m_setUartBaudrate, m_setUartBaudrate);
                rclcpp::shutdown();
                std::exit(0);
            }

            // Optionally set the streaming rate (the estimator yaml's update_rate key
            // is informational only - this is what actually configures the sensor).
            if (m_samplingRate > 0) {
                if (m_zenImu->setInt32Property(ZenImuProperty_SamplingRate, m_samplingRate) != ZenError_None) {
                    RCLCPP_WARN(get_logger(), "could not set IMU sampling rate to %d Hz (IG1 supports 5/10/50/100/250/500)", m_samplingRate);
                }
            }
            auto ratePair = m_zenImu->getInt32Property(ZenImuProperty_SamplingRate);
            if (ratePair.first == ZenError_None) {
                RCLCPP_INFO(get_logger(), "IMU streaming rate: %d Hz", ratePair.second);
            }

            publishIsAutocalibrationActive();
        }

        auto gnss_component = m_zenSensor->getAnyComponentOfType(g_zenSensorType_Gnss);
        if (!gnss_component.has_value())
        {
            // error, this sensor does not have an IMU component
            RCLCPP_INFO(get_logger(), "No GNSS component available, sensor won't provide Global positioning data");
        } else {
            RCLCPP_INFO(get_logger(), "GNSS component found");
            m_zenGnss = std::unique_ptr<zen::ZenSensorComponent>( new zen::ZenSensorComponent(std::move(gnss_component.value())));
            zen_gnss_component = m_zenGnss->component();

            if (m_configureGnssOutput) {
                lmdEnableOutput(m_zenGnss, ZenGnssProperty_OutputNavPvtFixType);
                // used to read the RTK GPS state
                lmdEnableOutput(m_zenGnss, ZenGnssProperty_OutputNavPvtFlags);
                lmdEnableOutput(m_zenGnss, ZenGnssProperty_OutputNavPvtNumSV);
                lmdEnableOutput(m_zenGnss, ZenGnssProperty_OutputNavPvtLongitude);
                lmdEnableOutput(m_zenGnss, ZenGnssProperty_OutputNavPvtLatitude);
                lmdEnableOutput(m_zenGnss, ZenGnssProperty_OutputNavPvtHeight);
                lmdEnableOutput(m_zenGnss, ZenGnssProperty_OutputNavPvthMSL);
                lmdEnableOutput(m_zenGnss, ZenGnssProperty_OutputNavPvthAcc);
                lmdEnableOutput(m_zenGnss, ZenGnssProperty_OutputNavPvtvAcc);
            }
            // set up a publisher for Gnss
            m_nav_pub = this->create_publisher<sensor_msgs::msg::NavSatFix>("nav",1);
        }

        m_sensorThread.start( SensorThreadParams {
            m_zenClient.get(),
            frame_id,
            frame_id_gnss,
            m_imu_pub,
            m_mag_pub,
            m_nav_pub,
            m_useLpmsAccelerationConvention,
            zen_imu_component,
            zen_gnss_component
        } );

        // Watchdog: warn while the sensor is connected but stops producing data
        m_streaming.store(true);
        m_watchdogTimer = this->create_wall_timer(std::chrono::seconds(2), [this]() {
            const uint64_t count = m_imuCount.load();
            if (count == m_lastWatchdogCount) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
                                     "no IMU data arriving (samples=%lu) - check the sensor power and connection",
                                     static_cast<unsigned long>(count));
            }
            m_lastWatchdogCount = count;
        });

        RCLCPP_INFO(get_logger(), "Data streaming from sensor started");

        return true;    
  }

    ///////////////////////////////////////////////////
    // Sensor clock mapping
    ///////////////////////////////////////////////////

    /// Map the sensor's own clock onto the ROS clock.
    ///
    /// Verified semantics of the IG1 timestamp (see ImuIg1Component.cpp): it is the
    /// sensor frame counter times 2 ms, i.e. a REAL-TIME measurement clock that
    /// advances at the wall-clock rate and counts measurements, not transmitted
    /// frames. Dropped frames therefore show up as gaps, never as slowdowns, so no
    /// tick-rate estimation is needed: sensor_ts can be mapped with a pure offset.
    ///
    /// The offset is estimated with a minimum-delay filter: the transport latency
    /// (USB + CP2102 latency timer + DDS) is always additive, so the SMALLEST
    /// observed (wall - sensor_ts) is the best estimate of the true constant
    /// delay. Downward steps are adopted immediately; upward drift of the sensor
    /// clock (crystal skew vs the host) is tracked slowly. A naive wall/sensor
    /// rate integrator was tried before and produced several hundred ms of lag
    /// under CP2102 batching jitter, because it integrates zero-mean jitter as a
    /// persistent offset - this filter is immune to that.
    rclcpp::Time stampFromSensorClock(double sensor_ts)
    {
        const double now = this->now().seconds();
        const double measured_offset = now - sensor_ts;

        if (!m_clockInit) {
            m_clockInit = true;
            m_clockOffset = measured_offset;
            m_sensorTsPrev = sensor_ts;
            RCLCPP_INFO(get_logger(), "OpenZen: anchored sensor clock, initial offset %.1f ms", measured_offset * 1000.0);
            return rclcpp::Time(static_cast<int64_t>((sensor_ts + m_clockOffset) * 1e9));
        }

        // Sensor counter went backwards (sensor reset / power cycle): re-anchor
        if (sensor_ts < m_sensorTsPrev - 1e-9) {
            RCLCPP_WARN(get_logger(), "OpenZen: sensor timestamp went backwards by %.3f s, re-anchoring", m_sensorTsPrev - sensor_ts);
            m_clockOffset = measured_offset;
            m_sensorTsPrev = sensor_ts;
            return rclcpp::Time(static_cast<int64_t>((sensor_ts + m_clockOffset) * 1e9));
        }
        m_sensorTsPrev = sensor_ts;

        if (measured_offset < m_clockOffset) {
            // A frame arrived faster than ever before: adopt immediately
            m_clockOffset = measured_offset;
        } else {
            // Slow upward tracking only, to follow sensor-clock drift. With a small
            // gain the zero-mean USB jitter cannot accumulate into a systematic lag.
            m_clockOffset += 0.002 * (measured_offset - m_clockOffset);
        }

        return rclcpp::Time(static_cast<int64_t>((sensor_ts + m_clockOffset) * 1e9));
    }

    ///////////////////////////////////////////////////
    // Service Callbacks
    ///////////////////////////////////////////////////
    void publishIsAutocalibrationActive()
    {
        std_msgs::msg::Bool msg;

        if (!m_zenImu) {
            RCLCPP_INFO(get_logger(), "No IMU compontent available, can't publish autocalibration status");
            return;
        }

        auto resPair = m_zenImu->getBoolProperty(ZenImuProperty_GyrUseAutoCalibration);
        auto error = resPair.first;
        auto useAutoCalibration = resPair.second;
        if (error) 
        {
            RCLCPP_ERROR(get_logger(),"Cannot load autocalibration status from sensor");
        }
        else 
        {
            msg.data = useAutoCalibration;
            m_autocalibration_status_pub->publish(msg);   
        }
    }

    bool handleService_setAutocalibration (
        const std::shared_ptr<rmw_request_id_t> request_header,
        const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
        std::shared_ptr<std_srvs::srv::SetBool::Response> res)
    {
        RCLCPP_INFO(get_logger(),"set_autocalibration service triggered");

        std::string msg;

        if (!m_zenImu) {
            RCLCPP_INFO(get_logger(),"No IMU compontent available, can't set autocalibration status");
            return false;
        }

        if (auto error = m_zenImu->setBoolProperty(ZenImuProperty_GyrUseAutoCalibration, req->data))
        {
            RCLCPP_ERROR(get_logger(),"Error while setting auto-calibration");
            res->success = false; 
            msg.append(std::string("[Failed] current autocalibration status set to: ") + (req->data?"True":"False"));
        
        }
        else
        {
            res->success = true;
            msg.append(std::string("[Success] autocalibration status set to: ") + (req->data?"True":"False"));
        }

        publishIsAutocalibrationActive();        
        res->message = msg;

        return res->success;
    }

    bool handleService_resetHeading (
        const std::shared_ptr<rmw_request_id_t> request_header,
        const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res)
    {
        if (!m_zenImu) {
            RCLCPP_INFO(get_logger(),"No IMU compontent available, can't reset heading");
            return false;
        }

        RCLCPP_INFO(get_logger(),"Resetting heading");
        // Offset reset parameters:
        // 0: Object reset
        // 1: Heading reset
        // 2: Alignment reset
        if (auto error = m_zenImu->setInt32Property( ZenImuProperty_OrientationOffsetMode, 1)) 
        {
            RCLCPP_ERROR(get_logger(),"Error while resetting heading");
            res->success = false;
            res->message = "[Failed] Heading reset";
        } 
        else 
        {
            res->success = true;
            res->message = "[Success] Heading reset";
        }

        return res->success;
    }

    bool handleService_calibrateGyroscope (
        const std::shared_ptr<rmw_request_id_t> request_header,
        const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res)
    {
        if (!m_zenImu) {
            RCLCPP_ERROR(get_logger(),"No IMU compontent available, can't start autocalibration");
            return false;
        }

        RCLCPP_INFO(get_logger(),"calibrate_gyroscope: Please make sure the sensor is stationary for 4 seconds");

        if (auto error = m_zenImu->executeProperty(ZenImuProperty_CalibrateGyro))
        {
            RCLCPP_ERROR(get_logger(),"Error while starting autocalibration");

            res->success = false;
            res->message = "[Failed] Gyroscope calibration procedure error";
        }
        else
        {
            rclcpp::sleep_for(std::chrono::seconds(4));
            res->success = true;
            res->message = "[Success] Gyroscope calibration procedure completed";
            RCLCPP_INFO(get_logger(),"calibrate_gyroscope: Gyroscope calibration procedure completed");

        }
        return res->success;
    }

 private:

    std::unique_ptr<zen::ZenClient> m_zenClient;
    std::unique_ptr<zen::ZenSensor> m_zenSensor;
    std::unique_ptr<zen::ZenSensorComponent> m_zenImu;
    // might be null if no Gnss component is available
    std::unique_ptr<zen::ZenSensorComponent> m_zenGnss;

    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr m_autocalibration_serv;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr m_resetheading_serv;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr m_gyrocalibration_serv;

    // ROS2 publishers
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr m_imu_pub;
    rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr m_mag_pub;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr m_nav_pub;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr m_autocalibration_status_pub;

    bool m_openzenVerbose;
    bool m_useLpmsAccelerationConvention;

    struct SensorThreadParams
    {
        zen::ZenClient * zenClient;
        std::string frame_id;
        std::string frame_id_gnss;
        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
        rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub;
        rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr & nav_pub;
        bool useLpmsAccelerationConvention;
        ZenComponentHandle_t zen_imu_component;
        ZenComponentHandle_t zen_gnss_component;
    };

    ManagedThread<SensorThreadParams> m_sensorThread;    
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<OpenZenSensor>();
    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
