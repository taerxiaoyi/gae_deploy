#include "hardware/listener.h"

Listener::Listener(std::shared_ptr<const BaseRobotConfig> cfg) {
#ifdef USE_WEBCTRL
  if(cfg->enable_webctrl){
    // create WebCommand subscriber
    DBG_INFO("[Listener.Listener] Web Command Subscriber Starting ...");
    custom::ChannelFactory::Instance()->Init(cfg->mocap_domain_id);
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
    // 将收到的消息保存到成员变量
    web_command_ = msg;
    if(web_command_callback_) web_command_callback_(web_command_);
}

void Listener::SpecCmdsHandler(const WR_GAE_SpecCmds_Msg& msg) {
    // 将收到的消息保存到成员变量
    spec_cmds_ = msg;
}
#endif

void Listener::start() {
  if (isRunning_) return; 
  isRunning_ = true;
  keyboard_thread_ = std::thread(&Listener::listenKeyboard, this);
}

void Listener::stop() {
  isRunning_ = false;
}

void Listener::join() {
  if (keyboard_thread_.joinable())
    keyboard_thread_.join();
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

Listener::~Listener() {
  stop();
  join();
}
