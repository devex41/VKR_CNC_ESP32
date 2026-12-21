idf_component_register(
    SRCS "main.cpp" "linear_encoder.cpp"
    INCLUDE_DIRS "."
    PRIV_REQUIRES driver soc
)
