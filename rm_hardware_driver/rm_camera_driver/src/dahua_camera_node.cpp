#include <camera_info_manager/camera_info_manager.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/utilities.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <opencv2/opencv.hpp>
#include <signal.h>
#include "IMVApi.h"
#include "IMVDefines.h"

#include "rm_utils/logger/log.hpp"


namespace ist::camera_driver {

// 前向声明信号处理函数
class DahuaCameraNode;
static void signalHandler(int signum);

class DahuaCameraNode : public rclcpp::Node {
public:
    explicit DahuaCameraNode(const rclcpp::NodeOptions &options);
    ~DahuaCameraNode();

    // 将这些方法声明为public
    void stop();
    void close();

    // 将g_camera_ptr声明为static且public
    static DahuaCameraNode* g_camera_ptr;

private:
    void declareParameter();
    rcl_interfaces::msg::SetParametersResult parametersCallback(
        const std::vector<rclcpp::Parameter> &parameters);
    std::string get_imv_error_string(int error_code);

    bool camera_is_running_{false};
    bool image_rotation;

    rclcpp::Time last_time;
    rclcpp::Time now_time;

    sensor_msgs::msg::Image image_msg_;
    image_transport::CameraPublisher camera_pub_;

    int err = IMV_OK;
    IMV_HANDLE camera_handle_{nullptr};
    IMV_PixelConvertParam ConvertParam_;

    std::string camera_name_, camera_info_url_, frame_id_;
    std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
    sensor_msgs::msg::CameraInfo camera_info_;

    std::thread capture_thread_;
    OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;
};

// 初始化静态成员
DahuaCameraNode* DahuaCameraNode::g_camera_ptr = nullptr;

// 实现信号处理函数
static void signalHandler(int signum) {
    if (DahuaCameraNode::g_camera_ptr != nullptr) {
        RCLCPP_INFO(rclcpp::get_logger("dahua_camera"), "Shutting down camera...");
        DahuaCameraNode::g_camera_ptr->stop();
        DahuaCameraNode::g_camera_ptr->close();
    }
    exit(signum);
}

DahuaCameraNode::DahuaCameraNode(const rclcpp::NodeOptions &options) 
    : Node("dahua_camera", options)
{
    // 保存实例指针并注册信号处理
    g_camera_ptr = this;
    
    // 注册信号处理函数
    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);

    IST_REGISTER_LOGGER("camera_driver", "~/ist2024-log", INFO);
    IST_INFO("camera_driver", "Starting DahuaCameraNode!");

    IMV_DeviceList DeviceList;
    // enum device
    err = IMV_EnumDevices(&DeviceList, interfaceTypeUsb3);
    IST_INFO("camera_driver", "Found camera count = %d", DeviceList.nDevNum);

    while (DeviceList.nDevNum == 0 && rclcpp::ok()) {
        IST_ERROR("camera_driver", "No camera found!");
        RCLCPP_INFO(this->get_logger(), "%s", get_imv_error_string(err).c_str());
        std::this_thread::sleep_for(std::chrono::seconds(1));
        err = IMV_EnumDevices(&DeviceList, interfaceTypeUsb3);
    };

    IMV_CreateHandle(&camera_handle_, modeByCameraKey, DeviceList.pDevInfo[0].cameraKey);
    IMV_Open(camera_handle_);
    camera_is_running_ = true;

    // Get camera infomation
    int64_t WidthMax, HeightMax;
    IMV_GetIntFeatureMax(camera_handle_, "Width", &WidthMax);
    IMV_GetIntFeatureMax(camera_handle_, "Height", &HeightMax);
    image_msg_.data.reserve(WidthMax * HeightMax * 3);

    ConvertParam_.nWidth = WidthMax;
    ConvertParam_.nHeight = HeightMax;
    ConvertParam_.eBayerDemosaic = demosaicNearestNeighbor;
    ConvertParam_.eDstPixelFormat = gvspPixelBGR8;
    
    // Load camera info
    camera_name_ = this->declare_parameter("camera_name", "dahua_camera");
    camera_info_manager_ = 
        std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_name_);
    auto camera_info_url = 
        this->declare_parameter("camera_info_url", "package://rm_camera_driver/config/camera_info.yaml");//寻找配置文件
    frame_id_ = this->declare_parameter("camera_frame_id", "camera_optical_frame");    
    if (camera_info_manager_->validateURL(camera_info_url)) {
        camera_info_manager_->loadCameraInfo(camera_info_url);
        camera_info_= camera_info_manager_->getCameraInfo();
    } else {
        IST_WARN("camera_driver", "Invalid camera info URL: %s", camera_info_url.c_str());
    }


    camera_info_.header.frame_id = frame_id_;
    camera_info_.header.stamp = this->now();

    bool use_sensor_data_qos = this->declare_parameter("use_sensor_data_qos", true);
    auto qos = use_sensor_data_qos ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
    camera_pub_ = image_transport::create_camera_publisher(this, "/image_raw", qos);

    declareParameter();

    IMV_StartGrabbing(camera_handle_);

    
    params_callback_handle_ = this->add_on_set_parameters_callback(
        std::bind(&DahuaCameraNode::parametersCallback, this, std::placeholders::_1));

    capture_thread_ = std::thread{
        [this]() -> void {
            IMV_Frame Frame;
            IST_INFO("camera_driver", "Publishing image!");

            image_msg_.header.frame_id = "camera_optical_frame";
            image_msg_.encoding = "bgr8";
            last_time = this->now();

            while (rclcpp::ok() && camera_is_running_) {
                err = IMV_GetFrame(camera_handle_, &Frame, 1000);
                if (err == IMV_OK) {
                    ConvertParam_.nWidth = Frame.frameInfo.width;
                    ConvertParam_.nHeight = Frame.frameInfo.height;
                    ConvertParam_.ePixelFormat = Frame.frameInfo.pixelFormat;
                    ConvertParam_.pSrcData = Frame.pData;
                    ConvertParam_.nSrcDataLen = Frame.frameInfo.size;
                    ConvertParam_.nPaddingX = Frame.frameInfo.paddingX;
                    ConvertParam_.nPaddingY = Frame.frameInfo.paddingY;
                    ConvertParam_.eBayerDemosaic = demosaicNearestNeighbor;
                    ConvertParam_.eDstPixelFormat = gvspPixelBGR8;
                    ConvertParam_.pDstBuf = image_msg_.data.data();
                    ConvertParam_.nDstBufSize = ConvertParam_.nWidth * ConvertParam_.nHeight * 3;
                    ConvertParam_.nDstDataLen = ConvertParam_.nWidth * ConvertParam_.nHeight * 3;

                    IMV_PixelConvert(camera_handle_, &ConvertParam_);
                    if (image_rotation) {
                        cv::Mat temp(ConvertParam_.nHeight, ConvertParam_.nWidth, CV_8UC3, image_msg_.data.data());
                        cv::rotate(temp, temp, cv::ROTATE_180);
                        image_msg_.data.assign((const unsigned char *)temp.data, temp.dataend);
                        image_msg_.width = camera_info_.width = temp.cols;
                        image_msg_.height = camera_info_.height = temp.rows;
                    }
                    camera_info_.header.stamp = image_msg_.header.stamp = this->now();
                    image_msg_.height = Frame.frameInfo.height;
                    image_msg_.width = Frame.frameInfo.width;
                    image_msg_.step = Frame.frameInfo.width * 3;
                    image_msg_.data.resize(image_msg_.width * image_msg_.height * 3);
                    camera_pub_.publish(image_msg_, camera_info_);
                    IMV_ReleaseFrame(camera_handle_, &Frame);
                } else {
                    IST_INFO("camera_driver", "Get frame failed ! %s", get_imv_error_string(err).c_str());
                    IMV_StopGrabbing(camera_handle_);
                    IMV_StartGrabbing(camera_handle_);
                }
            }
        }};
}

DahuaCameraNode::~DahuaCameraNode()
{
    camera_is_running_ = false;
    if (capture_thread_.joinable()) {
        capture_thread_.join();
    }
    if (camera_handle_) {
        IMV_StopGrabbing(camera_handle_);
        IMV_Close(camera_handle_);
        IMV_DestroyHandle(&camera_handle_);
    }
    g_camera_ptr = nullptr;
    IST_INFO("camera_driver", "DahuaCameraNode destroyed!");
}

void DahuaCameraNode::stop() {
    if (camera_handle_) {
        IMV_StopGrabbing(camera_handle_);
        camera_is_running_ = false;
    }
}

void DahuaCameraNode::close() {
    if (camera_handle_) {
        IMV_Close(camera_handle_);
        IMV_DestroyHandle(&camera_handle_);
        camera_handle_ = nullptr;
    }
}

void DahuaCameraNode::declareParameter()
{
    // Acquisition Frame Rate
    IMV_SetBoolFeatureValue(camera_handle_, "AcquisitionFrameRateEnable", true);
    float acquisition_frame_rate = this->declare_parameter("acquisition_frame_rate", 100.0);
    IMV_SetDoubleFeatureValue(camera_handle_, "AcquisitionFrameRate", acquisition_frame_rate);
    RCLCPP_INFO(this->get_logger(), "Acquisition frame rate: %f", acquisition_frame_rate);

    // Exposure time
    double exposure_time = this->declare_parameter("exposure_time", 8050.0);
    IMV_SetDoubleFeatureValue(camera_handle_, "ExposureTime", exposure_time);
    RCLCPP_INFO(this->get_logger(), "Exposure time: %f", exposure_time);

    // Gain
    double gain = this->declare_parameter("gain", 12.5);
    RCLCPP_INFO(this->get_logger(), "GainRaw: %f", gain);

    // White balance
    IMV_SetEnumFeatureValue(camera_handle_, "BalanceWhiteAuto", 0);

    // Red
    IMV_SetEnumFeatureValue(camera_handle_, "BalanceWhiteAuto", 0);
    IMV_SetEnumFeatureValue(camera_handle_, "BalanceRatioSelector", 0);
    double BR_Red = this->declare_parameter("balance_ratio_red", 1.5);
    IMV_SetDoubleFeatureValue(camera_handle_, "BalanceRatio", BR_Red);
    RCLCPP_INFO(this->get_logger(), "RedBalanceRatio: %f", BR_Red);
    // Green
    IMV_SetEnumFeatureValue(camera_handle_, "BalanceWhiteAuto", 0);
    IMV_SetEnumFeatureValue(camera_handle_, "BalanceRatioSelector", 1);
    double BR_Green = this->declare_parameter("balance_ratio_green", 1.0);
    IMV_SetDoubleFeatureValue(camera_handle_, "BalanceRatio", BR_Green);
    RCLCPP_INFO(this->get_logger(), "GreenBalanceRatio: %f", BR_Green);
    // Blue
    IMV_SetEnumFeatureValue(camera_handle_, "BalanceWhiteAuto", 0);
    IMV_SetEnumFeatureValue(camera_handle_, "BalanceRatioSelector", 2);
    double BR_Blue = this->declare_parameter("balance_ratio_blue", 1.5);
    IMV_SetDoubleFeatureValue(camera_handle_, "BalanceRatio", BR_Blue);
    RCLCPP_INFO(this->get_logger(), "BlueBalanceRatio: %f", BR_Blue);

    // Image format
    int OffsetX = this->declare_parameter("offset_x", 0);
    IMV_SetIntFeatureValue(camera_handle_, "OffsetX", OffsetX);
    RCLCPP_INFO(this->get_logger(), "OffsetX: %d", OffsetX);

    int OffsetY = this->declare_parameter("offset_y", 0);
    IMV_SetIntFeatureValue(camera_handle_, "OffsetY", OffsetY);
    RCLCPP_INFO(this->get_logger(), "OffsetY: %d", OffsetY);

    int Width = this->declare_parameter("image_width", 1280);
    err = IMV_SetIntFeatureValue(camera_handle_, "Width", Width);
    RCLCPP_INFO(this->get_logger(), "ImageWidth: %d", Width);

    int Height = this->declare_parameter("image_height", 1024);
    err = IMV_SetIntFeatureValue(camera_handle_, "Height", Height);
    RCLCPP_INFO(this->get_logger(), "ImageHeight: %d", Height);

    // image_rotation parameter
    image_rotation = declare_parameter("image_rotation", false);
    RCLCPP_INFO(this->get_logger(), "ImageRotation: %d", image_rotation);
}

rcl_interfaces::msg::SetParametersResult DahuaCameraNode::parametersCallback(
    const std::vector<rclcpp::Parameter> &parameters)
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto &param : parameters) {
        if (param.get_name() == "exposure_time") {
            int status = IMV_SetDoubleFeatureValue(camera_handle_, "ExposureTime", param.as_double());
            if (IMV_OK != status) {
                result.successful = false;
                result.reason = "Failed to set exposure time, status = " + get_imv_error_string(status);
            }
        } else if (param.get_name() == "gain") {
            int status = IMV_SetDoubleFeatureValue(camera_handle_, "GainRaw", param.as_double());
            if (IMV_OK != status) {
                result.successful = false;
                result.reason = "Failed to set gain, status = " + get_imv_error_string(status);
            }
        } else if (param.get_name() == "balance_ratio_red") {
            IMV_SetEnumFeatureValue(camera_handle_, "BalanceRatioSelector", 0);
            int status = IMV_SetDoubleFeatureValue(camera_handle_, "BalanceRatio", param.as_double());
            if (IMV_OK != status) {
                result.successful = false;
                result.reason = "Failed to set red balance ratio, status = " + get_imv_error_string(status);
            }
        } else if (param.get_name() == "balance_ratio_green") {
            IMV_SetEnumFeatureValue(camera_handle_, "BalanceRatioSelector", 1);
            int status = IMV_SetDoubleFeatureValue(camera_handle_, "BalanceRatio", param.as_double());
            if (IMV_OK != status) {
                result.successful = false;
                result.reason = "Failed to set green balance ratio, status = " + get_imv_error_string(status);
            }
        } else if (param.get_name() == "balance_ratio_blue") {
            IMV_SetEnumFeatureValue(camera_handle_, "BalanceRatioSelector", 2);
            int status = IMV_SetDoubleFeatureValue(camera_handle_, "BalanceRatio", param.as_double());
            if (IMV_OK != status) {
                result.successful = false;
                result.reason = "Failed to set blue balance ratio, status = " + get_imv_error_string(status);
            }
        } else {
            result.successful = false;
            result.reason = "Unknown parameter: " + param.get_name();
        }
    }
    return result;
}

std::string DahuaCameraNode::get_imv_error_string(int error_code)
{
    switch (error_code) {
        case IMV_OK:
            return std::string("成功，无错误");
        case IMV_ERROR:
            return std::string("通用的错误");
        case IMV_INVALID_HANDLE:
            return std::string("错误或无效的句柄");
        case IMV_INVALID_PARAM:
            return std::string("错误的参数");
        case IMV_INVALID_FRAME_HANDLE:
            return std::string("错误或无效的帧句柄");
        case IMV_INVALID_FRAME:
            return std::string("无效的帧");
        case IMV_INVALID_RESOURCE:
            return std::string("相机/事件/流等资源无效");
        case IMV_INVALID_IP:
            return std::string("设备与主机的IP网段不匹配");
        case IMV_NO_MEMORY:
            return std::string("内存不足");
        case IMV_INSUFFICIENT_MEMORY:
            return std::string("传入的内存空间不足");
        case IMV_ERROR_PROPERTY_TYPE:
            return std::string("属性类型错误");
        case IMV_INVALID_ACCESS:
            return std::string("属性不可访问、或不能读/写、或读/写失败");
        case IMV_INVALID_RANGE:
            return std::string("属性值超出范围、或者不是步长整数倍");
        case IMV_NOT_SUPPORT:
            return std::string("设备不支持的功能");
        default:
            return std::string("未知错误");
    }
}

}  // namespace dahua_camera

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(ist::camera_driver::DahuaCameraNode)