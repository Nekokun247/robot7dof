// Dịch vụ trên Planning Scene của MoveIt (bản sao do PlanningSceneMonitor giữ, đồng bộ với move_group):
//   ~/compute_distances : khoảng cách gần nhất robot–vật cản và khâu–khâu (FCL, mesh thật), kèm điểm gần nhất,
//                          pháp tuyến và "chain" của khâu -> Python ghép thành gradient nᵀJ_p cho null-space.
//   ~/check_states      : kiểm tra va chạm + giới hạn khớp cho N bộ góc trong một lần gọi (thay N lần gọi
//                          /check_state_validity), tuỳ chọn tính khoảng cách nhỏ nhất của từng bộ góc.
// Phần học thuật (hàm mục tiêu H, gradient, chọn nhánh, làm trơn) vẫn ở robot7dof_bridge/kin.py; gói này chỉ thay
// lớp hình học xấp xỉ (hình con nhộng) bằng hình học chính xác mà MoveIt dùng để kiểm tra va chạm.

#include <algorithm>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <moveit/collision_detection/collision_common.hpp>
#include <moveit/planning_scene_monitor/planning_scene_monitor.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <rclcpp/rclcpp.hpp>

#include "robot7dof_scene_tools/srv/check_states.hpp"
#include "robot7dof_scene_tools/srv/compute_distances.hpp"

namespace cd = collision_detection;
using robot7dof_scene_tools::srv::CheckStates;
using robot7dof_scene_tools::srv::ComputeDistances;

class SceneTools
{
public:
  explicit SceneTools(const rclcpp::Node::SharedPtr& node) : node_(node)
  {
    group_name_ = node_->declare_parameter<std::string>("group", "arm");
    // Cặp tự va chạm luôn xét, kể cả khi SRDF đã tắt (Setup Assistant có thể tắt các cặp "Never" sau khi lấy mẫu
    // ngẫu nhiên, kể cả cổ tay – đế). Dạng "khâu_a:khâu_b". base_link gồm cả tấm ván -> thay cho "mặt bàn".
    // link7 không có hình va chạm trong URDF (thân gripper là tool_link) nên không liệt kê.
    self_pairs_ = node_->declare_parameter<std::vector<std::string>>(
        "self_pairs",
        { "link5:link0", "link5:link1", "link5:link2", "link5:base_link", "link6:link0", "link6:link1", "link6:link2",
          "link6:base_link", "tool_link:link0", "tool_link:link1", "tool_link:link2", "tool_link:base_link",
          "left_link:link0", "left_link:link1", "left_link:link2", "right_link:link0", "right_link:link1",
          "right_link:link2", "link4:link0", "link4:link1", "link4:base_link", "link3:base_link" });
    // true: xét thêm mọi cặp SRDF không tắt (giống move_group) -> gradient thấy đúng các cặp mà kiểm tra va chạm sẽ bắt.
    // false: chỉ self_pairs.
    node_->declare_parameter<bool>("use_srdf_pairs", true);
    psm_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(node_, "robot_description", "scene_tools_psm");
    if (!psm_->getPlanningScene())
      throw std::runtime_error("không nạp được robot_description / robot_description_semantic");
    psm_->startSceneMonitor("/monitored_planning_scene");
    psm_->startStateMonitor("/joint_states", "/attached_collision_object");
    if (!psm_->requestPlanningSceneState("/get_planning_scene"))
      RCLCPP_WARN(node_->get_logger(), "chưa lấy được Planning Scene từ move_group; sẽ cập nhật khi move_group chạy");

    const auto& model = psm_->getRobotModel();
    jmg_ = model->getJointModelGroup(group_name_);
    if (!jmg_)
      throw std::runtime_error("không có nhóm khớp '" + group_name_ + "' trong SRDF");
    const auto& arm = jmg_->getActiveJointModelNames();
    // chain(link) = 1 + chỉ số lớn nhất của khớp nhóm arm nằm trên đường từ gốc tới khâu (0 nếu khâu đứng yên):
    // cột Jacobian i của một điểm trên khâu chỉ khác 0 khi i < chain.
    for (const auto* lm : model->getLinkModels())
    {
      int k = 0;
      for (const auto* j = lm->getParentJointModel(); j; j = j->getParentLinkModel() ? j->getParentLinkModel()->getParentJointModel() : nullptr)
      {
        auto it = std::find(arm.begin(), arm.end(), j->getName());
        if (it != arm.end())
          k = std::max(k, static_cast<int>(it - arm.begin()) + 1);
      }
      chain_[lm->getName()] = k;
    }

    const auto& geo = model->getLinkModelNamesWithCollisionGeometry();
    for (const auto& pr : self_pairs_)
    {
      const auto c = pr.find(':');
      const std::string a = pr.substr(0, c), b = c == std::string::npos ? "" : pr.substr(c + 1);
      if (std::find(geo.begin(), geo.end(), a) == geo.end() || std::find(geo.begin(), geo.end(), b) == geo.end())
      {
        RCLCPP_WARN(node_->get_logger(), "self_pairs: bỏ qua '%s' (khâu không có hoặc không có hình va chạm)", pr.c_str());
        continue;
      }
      pairs_.emplace_back(a, b);
    }
    links_ = geo;

    srv_dist_ = node_->create_service<ComputeDistances>(
        "~/compute_distances",
        [this](const ComputeDistances::Request::SharedPtr rq, ComputeDistances::Response::SharedPtr rs) { distances(*rq, *rs); });
    srv_check_ = node_->create_service<CheckStates>(
        "~/check_states", [this](const CheckStates::Request::SharedPtr rq, CheckStates::Response::SharedPtr rs) { check(*rq, *rs); });
    RCLCPP_INFO(node_->get_logger(), "scene_tools sẵn sàng (nhóm '%s', %zu khớp)", group_name_.c_str(), arm.size());
  }

private:
  // Tên khâu mang vật thể (vật đang cầm -> khâu nó gắn vào) và chain của khâu đó; -1 nếu là vật cản trong world.
  std::pair<std::string, int> owner(const moveit::core::RobotState& st, const std::string& name, cd::BodyType type) const
  {
    if (type == cd::BodyTypes::ROBOT_LINK)
      return { name, chain_.at(name) };
    if (type == cd::BodyTypes::ROBOT_ATTACHED)
    {
      const auto* ab = st.getAttachedBody(name);
      const std::string l = ab ? ab->getAttachedLinkName() : name;
      return { l, chain_.count(l) ? chain_.at(l) : 0 };
    }
    return { name, -1 };
  }

  static cd::AllowedCollisionMatrix acmIgnoring(const cd::AllowedCollisionMatrix& base, const std::vector<std::string>& ignore)
  {
    cd::AllowedCollisionMatrix acm = base;
    for (const auto& id : ignore)
    {
      const auto c = id.find(':');
      if (c == std::string::npos)
        acm.setDefaultEntry(id, true);                     // "id": bỏ mọi va chạm có dính tới id
      else
        acm.setEntry(id.substr(0, c), id.substr(c + 1), true);  // "a:b": chỉ bỏ đúng cặp a–b
    }
    return acm;
  }

  // Ma trận cho phần tự va chạm, dựng lại mỗi lần gọi từ ACM của scene (đã áp ignore):
  //   - use_srdf_pairs: giữ nguyên các cặp khâu–khâu của SRDF (cặp kề nhau / "Never" được tắt, còn lại xét)
  //     ngược lại: tắt hết cặp khâu–khâu;
  //   - luôn bật các cặp self_pairs;
  //   - vật đang cầm giữ đúng mục của scene (touch_links cho phép chạm ngón kẹp, ignore bỏ hẳn).
  // Trước đây dùng một ma trận cố định không có mục cho vật đang cầm -> FCL coi "vật – ngón kẹp" là phải xét.
  cd::AllowedCollisionMatrix selfAcm(const cd::AllowedCollisionMatrix& scene_acm) const
  {
    cd::AllowedCollisionMatrix acm = scene_acm;
    if (!node_->get_parameter("use_srdf_pairs").as_bool())   // đọc mỗi lần: đổi được bằng ros2 param set
      for (std::size_t i = 0; i < links_.size(); ++i)
        for (std::size_t j = i + 1; j < links_.size(); ++j)
          acm.setEntry(links_[i], links_[j], true);
    for (const auto& [a, b] : pairs_)
      acm.setEntry(a, b, false);
    return acm;
  }

  bool setArm(moveit::core::RobotState& st, const double* q) const
  {
    st.setJointGroupPositions(jmg_, q);
    st.update();
    return true;
  }

  void distances(const ComputeDistances::Request& rq, ComputeDistances::Response& rs) const
  {
    const std::size_t n = jmg_->getVariableCount();
    if (rq.positions.size() != n)
    {
      RCLCPP_ERROR(node_->get_logger(), "compute_distances: cần %zu góc khớp, nhận %zu", n, rq.positions.size());
      rs.frame = "";                      // Python coi frame rỗng là lỗi (không lẫn với "không có cặp nào gần")
      return;
    }
    planning_scene_monitor::LockedPlanningSceneRO ls(psm_);
    moveit::core::RobotState st(ls->getCurrentState());
    setArm(st, rq.positions.data());
    const auto acm = acmIgnoring(ls->getAllowedCollisionMatrix(), rq.ignore);
    const auto acm_self = selfAcm(acm);

    cd::DistanceRequest req;
    req.enable_nearest_points = true;
    req.enable_signed_distance = true;
    req.type = cd::DistanceRequestTypes::SINGLE;  // khoảng cách nhỏ nhất cho từng cặp vật thể
    req.acm = &acm;
    req.group_name = group_name_;
    req.enableGroup(psm_->getRobotModel());  // chỉ các khâu do nhóm arm làm chuyển động (bỏ base_link + ván cố định)
    req.distance_threshold = rq.max_distance > 0.0 ? rq.max_distance : std::numeric_limits<double>::max();
    rs.frame = ls->getPlanningFrame();

    auto collect = [&](const cd::DistanceResult& res) {
      for (const auto& [pair, list] : res.distances)
      {
        for (const auto& d : list)
        {
          if (d.distance >= req.distance_threshold)
            continue;
          // phía "body" là phía robot; với cặp khâu–khâu lấy link_names[0]
          int a = 0;
          if (d.body_types[0] == cd::BodyTypes::WORLD_OBJECT)
            a = 1;
          const int b = 1 - a;
          const auto [la, ka] = owner(st, d.link_names[a], d.body_types[a]);
          const auto [lb, kb] = owner(st, d.link_names[b], d.body_types[b]);
          Eigen::Vector3d nrm = d.nearest_points[a] - d.nearest_points[b];
          if (d.distance > 1e-5 && nrm.norm() > 1e-9)
            nrm.normalize();
          else  // chạm / lún: dùng pháp tuyến FCL (từ link_names[0] sang [1]) đổi chiều cho đúng "từ other sang body"
            nrm = (a == 0 ? -1.0 : 1.0) * d.normal.normalized();
          rs.body.push_back(d.link_names[a]);
          rs.link.push_back(la);
          rs.chain.push_back(ka);
          rs.other.push_back(d.link_names[b]);
          rs.other_chain.push_back(kb);
          rs.distance.push_back(d.distance);
          geometry_msgs::msg::Point p, po;
          p.x = d.nearest_points[a].x(); p.y = d.nearest_points[a].y(); p.z = d.nearest_points[a].z();
          po.x = d.nearest_points[b].x(); po.y = d.nearest_points[b].y(); po.z = d.nearest_points[b].z();
          rs.point.push_back(p);
          rs.other_point.push_back(po);
          geometry_msgs::msg::Vector3 v;
          v.x = nrm.x(); v.y = nrm.y(); v.z = nrm.z();
          rs.normal.push_back(v);
        }
      }
    };
    cd::DistanceResult res;
    ls->getCollisionEnv()->distanceRobot(req, res, st);
    collect(res);
    if (rq.include_self)
    {
      cd::DistanceRequest rs_req = req;
      rs_req.acm = &acm_self;
      cd::DistanceResult rself;
      ls->getCollisionEnvUnpadded()->distanceSelf(rs_req, rself, st);
      collect(rself);
    }
  }

  void check(const CheckStates::Request& rq, CheckStates::Response& rs) const
  {
    const std::size_t n = jmg_->getVariableCount();
    rs.first_invalid = -1;
    if (rq.positions.size() % n != 0)
    {
      RCLCPP_ERROR(node_->get_logger(), "check_states: số góc khớp phải là bội của %zu", n);
      return;
    }
    planning_scene_monitor::LockedPlanningSceneRO ls(psm_);
    moveit::core::RobotState st(ls->getCurrentState());
    const auto acm = acmIgnoring(ls->getAllowedCollisionMatrix(), rq.ignore);
    const auto acm_self = selfAcm(acm);
    const std::size_t m = rq.positions.size() / n;
    for (std::size_t i = 0; i < m; ++i)
    {
      setArm(st, rq.positions.data() + i * n);
      std::string why;
      if (!st.satisfiesBounds(jmg_))
        why = "vượt giới hạn khớp";
      else
      {
        cd::CollisionRequest creq;
        creq.contacts = true;
        creq.max_contacts = 1;
        cd::CollisionResult cres;
        ls->checkCollision(creq, cres, st, acm);  // như move_group: vật cản + tự va chạm theo SRDF
        if (!cres.collision)                       // thêm các cặp self_pairs (SRDF có thể đã tắt)
          ls->getCollisionEnvUnpadded()->checkSelfCollision(creq, cres, st, acm_self);
        if (cres.collision)
          why = cres.contacts.empty() ? "va chạm" : cres.contacts.begin()->first.first + " chạm " + cres.contacts.begin()->first.second;
      }
      rs.valid.push_back(why.empty());
      rs.contact.push_back(why);
      if (!why.empty() && rs.first_invalid < 0)
        rs.first_invalid = static_cast<int>(i);
      if (rq.compute_distance)
      {
        cd::DistanceRequest req;
        req.enable_nearest_points = false;
        req.type = cd::DistanceRequestTypes::GLOBAL;
        req.acm = &acm;
        req.group_name = group_name_;
        req.enableGroup(psm_->getRobotModel());
        cd::DistanceResult r1, r2;
        ls->getCollisionEnv()->distanceRobot(req, r1, st);
        cd::DistanceRequest rs_req = req;
        rs_req.acm = &acm_self;
        ls->getCollisionEnvUnpadded()->distanceSelf(rs_req, r2, st);
        // không có cặp nào: MoveIt để distance = DBL_MAX -> trả +inf và tên cặp rỗng
        auto put = [](const cd::DistanceResultsData& d, std::vector<double>& dist, std::vector<std::string>& pair) {
          const bool none = d.distance >= 0.5 * std::numeric_limits<double>::max();
          dist.push_back(none ? std::numeric_limits<double>::infinity() : d.distance);
          pair.push_back(none ? "" : d.link_names[0] + "–" + d.link_names[1]);
        };
        put(r1.minimum_distance, rs.min_distance, rs.min_pair);
        put(r2.minimum_distance, rs.min_self_distance, rs.min_self_pair);
      }
      if (!why.empty() && rq.stop_at_first)
        break;
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::string group_name_;
  planning_scene_monitor::PlanningSceneMonitorPtr psm_;
  const moveit::core::JointModelGroup* jmg_ = nullptr;
  std::map<std::string, int> chain_;
  std::vector<std::string> self_pairs_;
  std::vector<std::pair<std::string, std::string>> pairs_;
  std::vector<std::string> links_;
  rclcpp::Service<ComputeDistances>::SharedPtr srv_dist_;
  rclcpp::Service<CheckStates>::SharedPtr srv_check_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("scene_tools", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(false));
  try
  {
    SceneTools tools(node);
    rclcpp::spin(node);
  }
  catch (const std::exception& e)
  {
    RCLCPP_FATAL(node->get_logger(), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
