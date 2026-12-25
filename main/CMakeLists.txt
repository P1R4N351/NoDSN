idf_component_register(SRCS "app_main.c" "dsn/dsn_rs.c" "dsn/dsn_phy.c"
                       INCLUDE_DIRS "." "dsn"
                       REQUIRES esp_sdr sdr_os esp_timer heap freertos)

set_source_files_properties(dsn/dsn_rs.c dsn/dsn_phy.c
                            PROPERTIES COMPILE_OPTIONS "-O2;-Wall;-Wextra;-Werror")
set_source_files_properties(dsn/dsn_rs.c dsn/dsn_phy.c
                            PROPERTIES COMPILE_DEFINITIONS "DSN_RX_ONLY=1")
