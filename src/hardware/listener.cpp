#include "hardware/listener.h"

Listener::Listener(std::shared_ptr<const BaseRobotConfig> cfg) 
: cfg_(cfg)
{
  bool need_init = cfg->enable_mocap_cmd_control;
  
#ifdef USE_WEBCTRL
  need_init = need_init || cfg->enable_webctrl;
#endif

  if(need_init) custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id); 
  if(cfg->enable_mocap_cmd_control){
    mocap_ue_cmd_subscriber_ = std::make_unique<custom::ChannelSubscriber<MocapUECMDData_Msg>>(
      cfg->mocap_ue5_cmd_topic, 
      &MocapUECMDData_Msg_desc,
      [this](const MocapUECMDData_Msg& msg) { this->MocapUECommandHandler(msg); }
    );
    mocap_ue_cmd_subscriber_->InitChannel(); 
    FRC_INFO("[Listener.Const] Enable Mocap UE command control");
  }
  
#ifdef USE_WEBCTRL
  if(cfg->enable_webctrl){
    // create WebCommand subscriber
    DBG_INFO("[Listener.Const] Web Command Subscriber Starting ...");
    web_command_subscriber_ = std::make_unique<custom::ChannelSubscriber<WR_GAE_WebCmds_Msg>>(
      cfg->web_cmds_topic, 
      &WR_GAE_WebCmds_Msg_desc,
      [this](const WR_GAE_WebCmds_Msg& msg) { this->WebCommandHandler(msg); }
    );
    web_command_subscriber_->InitChannel(); 
    
    spec_cmds_subscriber_ = std::make_unique<custom::ChannelSubscriber<WR_GAE_SpecCmds_Msg>>(
      cfg->spec_cmds_topic, 
      &WR_GAE_SpecCmds_Msg_desc,
      [this](const WR_GAE_SpecCmds_Msg& msg) { this->SpecCmdsHandler(msg); }
    );
    spec_cmds_subscriber_->InitChannel(); 
  }
#endif
}

#ifdef USE_WEBCTRL
void Listener::WebCommandHandler(const WR_GAE_WebCmds_Msg& msg) {
  web_command_ = msg;
  if(web_command_callback_) web_command_callback_(web_command_);
}

void Listener::SpecCmdsHandler(const WR_GAE_SpecCmds_Msg& msg) {
  spec_cmds_ = msg;
}
#endif

void Listener::MocapUECommandHandler(const MocapUECMDData_Msg& msg) {
  mocap_ue_cmd_msg_ = msg;

  int idx = cfg_->robot_id - 1;
  if(idx < 0) return; 
  if(msg.xkey[idx] == 0){
    int cmd = msg.button;
    gamepad_.mocap_cmd_moveto_default_pos_btn.update(cmd == 2);
    gamepad_.mocap_cmd_start_policy_btn.update(cmd == 3);
    gamepad_.mocap_cmd_emergency_btn.update(cmd == 1);
  }
}

void Listener::start() {
  if (isRunning_) return; 
  isRunning_ = true;
  keyboard_thread_ = std::thread(&Listener::listenKeyboard, this);
}

void Listener::printGamepadStatus(){
  FRC_INFO("========== Gamepad ==========");

  FRC_INFO("Axis  lx:" << gamepad_.lx
        << " ly:" << gamepad_.ly
        << " rx:" << gamepad_.rx
        << " ry:" << gamepad_.ry
        << " lt:" << gamepad_.lt
        << " rt:" << gamepad_.rt);

  FRC_INFO("Buttons A:" << gamepad_.A.pressed
        << " B:" << gamepad_.B.pressed
        << " X:" << gamepad_.X.pressed
        << " Y:" << gamepad_.Y.pressed);

  FRC_INFO("L1:" << gamepad_.L1.pressed
        << " R1:" << gamepad_.R1.pressed
        << " L2btn:" << gamepad_.L2btn.pressed
        << " R2btn:" << gamepad_.R2btn.pressed);

  FRC_INFO("start:" << gamepad_.start.pressed
        << " select:" << gamepad_.select.pressed
        << " up:" << gamepad_.up.pressed
        << " down:" << gamepad_.down.pressed
        << " left:" << gamepad_.left.pressed
        << " right:" << gamepad_.right.pressed);

  FRC_INFO("emergency_btn:" << gamepad_.emergency_btn.pressed
        << " moveto_default_pos_btn:" << gamepad_.moveto_default_pos_btn.pressed
        << " start_policy_btn:" << gamepad_.start_policy_btn.pressed
        << " hold_position_mode_btn:" << gamepad_.hold_position_mode_btn.pressed
        << " cmd_reset_btn:" << gamepad_.cmd_reset_btn.pressed);

  FRC_INFO("==========================================");
}

void Listener::listenKeyboard() {
  FRC_INFO("[Listener.kbd] predefine:press_z_exit");
  while (isRunning()) {
    if (kbhit()) {
      char c = getchar();

      // lowercase
      c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
      if (c != '\n') {
        keyboard_input_ = c;
        FRC_INFO("[Listener.kbd] Pressed Button: " << c);

        // exit keyboard listener
        if (c == 'z') {
          FRC_INFO("[Listener.kbd] Received 'z', stopping listener.");
          stop();
          break;
        }

        // callback func
        try {
          if (key_callback_) {
            key_callback_(c);
          }
        } catch (const std::exception& e) {
          FRC_ERROR("[Listener.kbd] Exception in key callback: " << e.what());
        }
      }
    } else {
      usleep(10000);  
    }
  }
  FRC_INFO("[Listener.kbd] predefine:keyboard_listener_terminated");
}

void Listener::stop() {
  isRunning_ = false;
}

void Listener::join() {
  if (keyboard_thread_.joinable())
    keyboard_thread_.join();
}

Listener::~Listener() {
  stop();
  join();
}
