cmake_minimum_required(VERSION 3.0.2)
project(auto_nav_26)

## Bağımlılıkları bul
find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  message_generation
)

## Servis dosyalarını ekle
add_service_files(
  FILES
  LatLon.srv
  Mission.srv
)

## Mesajları/Servisleri üret
generate_messages(
  DEPENDENCIES
  std_msgs
)

## Paket bilgilerini tanımla
catkin_package(
  CATKIN_DEPENDS rospy std_msgs message_runtime
)

## Python scriptlerini kurulabilir yap (Opsiyonel ama önerilir)
catkin_install_python(PROGRAMS
  scripts/spiral_search.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)