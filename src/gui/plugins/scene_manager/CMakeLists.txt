gz_add_gui_plugin(GzSceneManager
  SOURCES GzSceneManager.cc
  QT_HEADERS GzSceneManager.hh
  TEST_SOURCES GzSceneManager_TEST.cc
  PRIVATE_LINK_LIBS
    ${PROJECT_LIBRARY_TARGET_NAME}-rendering
    gz-utils::gz-utils
)
