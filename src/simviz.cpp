#include "simviz/SimVizRedisInterface.h"
#include "simviz/SimVizConfigParser.h"
#include "MainRedisInterface.h"

int main(int argc, char **argv)
{
     SaiModel::URDF_FOLDERS["ROBOT_MODELS_FOLDER"] = string(ROBOT_MODELS_FOLDER);
     SaiModel::URDF_FOLDERS["WORLD_FILES_FOLDER"] = string(WORLD_FILES_FOLDER);
     SaiModel::URDF_FOLDERS["CONFIG_FILES_FOLDER"] = string(CONFIG_FILES_FOLDER);

     std::string config_folder_path = std::string(CONFIG_FILES_FOLDER);
     std::string config_file = "simviz_config.xml";
     SaiInterfaces::MainRedisInterface main_interface(config_folder_path,
                                                      config_file);
     return 0;
}