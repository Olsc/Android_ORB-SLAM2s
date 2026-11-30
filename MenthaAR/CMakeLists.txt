cmake_minimum_required(VERSION 3.10.2)

set(CMAKE_VERBOSE_MAKEFILE on)

project(MenthaAR C CXX)

# 16 KB 内存页对齐链接选项
add_link_options("-Wl,-z,max-page-size=16384")

# Release 构建编译选项：O3、NDEBUG 与 ThinLTO
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG -flto=thin" CACHE STRING "" FORCE)
set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "-O3 -DNDEBUG -flto=thin" CACHE STRING "" FORCE)
set(CMAKE_CXX_FLAGS_DEBUG "-O2 -g" CACHE STRING "" FORCE)
set(CMAKE_C_FLAGS_RELEASE "-O3 -DNDEBUG -flto=thin" CACHE STRING "" FORCE)
set(CMAKE_C_FLAGS_RELWITHDEBINFO "-O3 -DNDEBUG -flto=thin" CACHE STRING "" FORCE)
set(CMAKE_C_FLAGS_DEBUG "-O2 -g" CACHE STRING "" FORCE)

set(ARCH_SPECIFIC_OPTIMIZATION_FLAGS "")

if(ANDROID_ABI STREQUAL "arm64-v8a" OR CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)")
    # ARM64：使用 ARMv8.0-A 基线，兼容全部大小核架构
    list(APPEND ARCH_SPECIFIC_OPTIMIZATION_FLAGS "-march=armv8-a")
    message(STATUS "[MenthaAR] 针对目标架构 ARM64 (arm64-v8a) 启用基础优化: ${ARCH_SPECIFIC_OPTIMIZATION_FLAGS}")

elseif(ANDROID_ABI STREQUAL "armeabi-v7a" OR CMAKE_SYSTEM_PROCESSOR MATCHES "^(armv7|arm)")
    # ARMv7-A：启用 NEON-VFPv4 与 softfp 浮点调用约定
    list(APPEND ARCH_SPECIFIC_OPTIMIZATION_FLAGS "-mfpu=neon-vfpv4" "-mfloat-abi=softfp")
    message(STATUS "[MenthaAR] 针对目标架构 ARMv7-A (armeabi-v7a) 启用专属优化: ${ARCH_SPECIFIC_OPTIMIZATION_FLAGS}")

elseif(ANDROID_ABI STREQUAL "x86_64" OR CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)")
    # x86_64：启用 x86-64-v2 基线（SSE3/SSSE3/SSE4.1/SSE4.2/POPCNT），
    # 支持 ORB 汉明距离的硬件 popcount 指令及 Eigen/OpenCV 向量化
    list(APPEND ARCH_SPECIFIC_OPTIMIZATION_FLAGS "-march=x86-64-v2" "-mssse3" "-msse4.1" "-msse4.2" "-mpopcnt")
    message(STATUS "[MenthaAR] 针对目标架构 x86_64 启用专属优化: ${ARCH_SPECIFIC_OPTIMIZATION_FLAGS}")

elseif(ANDROID_ABI STREQUAL "x86" OR CMAKE_SYSTEM_PROCESSOR MATCHES "^(i[3-6]86|x86)")
    # x86 32 位：启用 SSSE3/SSE4.1/SSE4.2、硬件 POPCNT 与 SSE 浮点运算
    list(APPEND ARCH_SPECIFIC_OPTIMIZATION_FLAGS "-mssse3" "-msse4.1" "-msse4.2" "-mpopcnt" "-mfpmath=sse")
    message(STATUS "[MenthaAR] 针对目标架构 x86 (32-bit) 启用专属优化: ${ARCH_SPECIFIC_OPTIMIZATION_FLAGS}")

elseif(ANDROID_ABI STREQUAL "riscv64" OR CMAKE_SYSTEM_PROCESSOR MATCHES "^(riscv64|riscv)")
    # RISC-V 64 位：启用 RV64GCV（RVV 1.0）与 Zba/Zbb/Zbs 位操作扩展，
    # 其中 Zbb 提供 cpop 指令，用于 ORB 汉明距离的硬件计算
    list(APPEND ARCH_SPECIFIC_OPTIMIZATION_FLAGS "-march=rv64gcv_zba_zbb_zbs")
    message(STATUS "[MenthaAR] 针对目标架构 RISC-V 64 (riscv64) 启用专属优化: ${ARCH_SPECIFIC_OPTIMIZATION_FLAGS}")

else()
    message(STATUS "[MenthaAR] 当前架构 (ABI: ${ANDROID_ABI}, ARCH: ${CMAKE_SYSTEM_PROCESSOR}) 使用默认优化配置")
endif()

include_directories(${CMAKE_CURRENT_BINARY_DIR})

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=gnu++11 -fexceptions -frtti")

ADD_LIBRARY(g2o
        src/main/cpp/Thirdparty/g2o/g2o/types/types_sba.h
        src/main/cpp/Thirdparty/g2o/g2o/types/types_six_dof_expmap.h
        src/main/cpp/Thirdparty/g2o/g2o/types/types_sba.cpp
        src/main/cpp/Thirdparty/g2o/g2o/types/types_six_dof_expmap.cpp
        src/main/cpp/Thirdparty/g2o/g2o/types/types_seven_dof_expmap.cpp
        src/main/cpp/Thirdparty/g2o/g2o/types/types_seven_dof_expmap.h
        src/main/cpp/Thirdparty/g2o/g2o/types/se3quat.h
        src/main/cpp/Thirdparty/g2o/g2o/types/se3_ops.h
        src/main/cpp/Thirdparty/g2o/g2o/types/se3_ops.hpp
        src/main/cpp/Thirdparty/g2o/g2o/core/base_edge.h
        src/main/cpp/Thirdparty/g2o/g2o/core/base_binary_edge.h
        src/main/cpp/Thirdparty/g2o/g2o/core/hyper_graph_action.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/base_binary_edge.hpp
        src/main/cpp/Thirdparty/g2o/g2o/core/hyper_graph_action.h
        src/main/cpp/Thirdparty/g2o/g2o/core/base_multi_edge.h
        src/main/cpp/Thirdparty/g2o/g2o/core/hyper_graph.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/base_multi_edge.hpp
        src/main/cpp/Thirdparty/g2o/g2o/core/hyper_graph.h
        src/main/cpp/Thirdparty/g2o/g2o/core/base_unary_edge.h
        src/main/cpp/Thirdparty/g2o/g2o/core/linear_solver.h
        src/main/cpp/Thirdparty/g2o/g2o/core/base_unary_edge.hpp
        src/main/cpp/Thirdparty/g2o/g2o/core/marginal_covariance_cholesky.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/base_vertex.h
        src/main/cpp/Thirdparty/g2o/g2o/core/marginal_covariance_cholesky.h
        src/main/cpp/Thirdparty/g2o/g2o/core/base_vertex.hpp
        src/main/cpp/Thirdparty/g2o/g2o/core/matrix_structure.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/batch_stats.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/matrix_structure.h
        src/main/cpp/Thirdparty/g2o/g2o/core/batch_stats.h
        src/main/cpp/Thirdparty/g2o/g2o/core/openmp_mutex.h
        src/main/cpp/Thirdparty/g2o/g2o/core/block_solver.h
        src/main/cpp/Thirdparty/g2o/g2o/core/block_solver.hpp
        src/main/cpp/Thirdparty/g2o/g2o/core/parameter.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/parameter.h
        src/main/cpp/Thirdparty/g2o/g2o/core/cache.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/cache.h
        src/main/cpp/Thirdparty/g2o/g2o/core/optimizable_graph.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/optimizable_graph.h
        src/main/cpp/Thirdparty/g2o/g2o/core/solver.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/solver.h
        src/main/cpp/Thirdparty/g2o/g2o/core/creators.h
        src/main/cpp/Thirdparty/g2o/g2o/core/optimization_algorithm_factory.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/estimate_propagator.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/optimization_algorithm_factory.h
        src/main/cpp/Thirdparty/g2o/g2o/core/estimate_propagator.h
        src/main/cpp/Thirdparty/g2o/g2o/core/factory.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/optimization_algorithm_property.h
        src/main/cpp/Thirdparty/g2o/g2o/core/factory.h
        src/main/cpp/Thirdparty/g2o/g2o/core/sparse_block_matrix.h
        src/main/cpp/Thirdparty/g2o/g2o/core/sparse_optimizer.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/sparse_block_matrix.hpp
        src/main/cpp/Thirdparty/g2o/g2o/core/sparse_optimizer.h
        src/main/cpp/Thirdparty/g2o/g2o/core/hyper_dijkstra.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/hyper_dijkstra.h
        src/main/cpp/Thirdparty/g2o/g2o/core/parameter_container.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/parameter_container.h
        src/main/cpp/Thirdparty/g2o/g2o/core/optimization_algorithm.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/optimization_algorithm.h
        src/main/cpp/Thirdparty/g2o/g2o/core/optimization_algorithm_with_hessian.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/optimization_algorithm_with_hessian.h
        src/main/cpp/Thirdparty/g2o/g2o/core/optimization_algorithm_levenberg.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/optimization_algorithm_levenberg.h
        src/main/cpp/Thirdparty/g2o/g2o/core/jacobian_workspace.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/jacobian_workspace.h
        src/main/cpp/Thirdparty/g2o/g2o/core/robust_kernel.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/robust_kernel.h
        src/main/cpp/Thirdparty/g2o/g2o/core/robust_kernel_factory.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/robust_kernel_factory.h
        src/main/cpp/Thirdparty/g2o/g2o/core/robust_kernel_impl.cpp
        src/main/cpp/Thirdparty/g2o/g2o/core/robust_kernel_impl.h
        src/main/cpp/Thirdparty/g2o/g2o/stuff/string_tools.h
        src/main/cpp/Thirdparty/g2o/g2o/stuff/color_macros.h
        src/main/cpp/Thirdparty/g2o/g2o/stuff/macros.h
        src/main/cpp/Thirdparty/g2o/g2o/stuff/timeutil.cpp
        src/main/cpp/Thirdparty/g2o/g2o/stuff/misc.h
        src/main/cpp/Thirdparty/g2o/g2o/stuff/timeutil.h
        src/main/cpp/Thirdparty/g2o/g2o/stuff/os_specific.c
        src/main/cpp/Thirdparty/g2o/g2o/stuff/os_specific.h
        src/main/cpp/Thirdparty/g2o/g2o/stuff/string_tools.cpp
        src/main/cpp/Thirdparty/g2o/g2o/stuff/property.cpp
        src/main/cpp/Thirdparty/g2o/g2o/stuff/property.h
        )

include_directories(
        src/main/cpp
        src/main/cpp/include
        src/main/cpp/Thirdparty
        src/main/cpp/Thirdparty/g2o
        src/main/cpp/Thirdparty/srrg_hbst
)

# PUBLIC：所有链接 g2o 的目标（MenthaAR_Engine 直接内联访问 g2o::SE3Quat / BaseVertex 等含 Eigen 成员的类）
# 必须与 g2o 使用相同的 Eigen 对齐配置，否则同一类型在两侧的 sizeof / 成员偏移不同（ODR 违规）。
# Eigen 3.2.8 没有 EIGEN_MAX_ALIGN_BYTES（3.3 引入），该宏在本项目中无效，已移除。
target_compile_definitions(g2o PUBLIC
        EIGEN_DONT_ALIGN_STATICALLY
        EIGEN_DISABLE_UNALIGNED_ARRAY_ASSERT)

if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    target_compile_options(g2o PRIVATE
            $<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:-O3 -g -fno-omit-frame-pointer -fno-strict-aliasing -flto=thin>
            $<$<CONFIG:Debug>:-O2 -g -fno-omit-frame-pointer -fno-strict-aliasing>)
    target_link_options(g2o PRIVATE
            $<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:-flto=thin -O3>)
else()
    target_compile_options(g2o PRIVATE
            $<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:-O3 -g -fno-omit-frame-pointer -fno-strict-aliasing -flto>
            $<$<CONFIG:Debug>:-O2 -g -fno-omit-frame-pointer -fno-strict-aliasing>)
    target_link_options(g2o PRIVATE
            $<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:-flto -O3>)
endif()

# 将架构相关编译选项应用到 g2o（Release 与 RelWithDebInfo）
if(ARCH_SPECIFIC_OPTIMIZATION_FLAGS)
    foreach(opt_flag IN LISTS ARCH_SPECIFIC_OPTIMIZATION_FLAGS)
        target_compile_options(g2o PRIVATE
            $<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:${opt_flag}>)
    endforeach()
endif()

# SLAM 核心源码列表，供引擎共享库复用
set(MENTHA_CORE_SOURCES
        src/main/cpp/src/System.cc
        src/main/cpp/src/Tracking.cc
        src/main/cpp/src/LocalMapping.cc
        src/main/cpp/src/LoopClosing.cc
        src/main/cpp/src/ORBextractor.cc
        src/main/cpp/src/ORBmatcher.cc
        src/main/cpp/src/FrameDrawer.cc
        src/main/cpp/src/Converter.cc
        src/main/cpp/src/MapPoint.cc
        src/main/cpp/src/KeyFrame.cc
        src/main/cpp/src/Map.cc
        src/main/cpp/src/Optimizer.cc
        src/main/cpp/src/PnPsolver.cc
        src/main/cpp/src/Frame.cc
        src/main/cpp/src/KeyFrameDatabase.cc
        src/main/cpp/src/Sim3Solver.cc
        src/main/cpp/src/Initializer.cc
        src/main/cpp/mcv/fast.cc
        src/main/cpp/mcv/imgproc.cc
        src/main/cpp/mcv/mat.cc
        src/main/cpp/mcv/decomp.cc
        )

# 单一共享库目标：libMenthaAR_Engine.so
add_library(MenthaAR_Engine SHARED
        # SLAM 核心组件
        src/main/cpp/include/System.h
        src/main/cpp/include/Tracking.h
        src/main/cpp/include/LocalMapping.h
        src/main/cpp/include/LoopClosing.h
        src/main/cpp/include/ORBextractor.h
        src/main/cpp/include/ORBmatcher.h
        src/main/cpp/include/FrameDrawer.h
        src/main/cpp/include/Converter.h
        src/main/cpp/include/MapPoint.h
        src/main/cpp/include/KeyFrame.h
        src/main/cpp/include/Map.h
        src/main/cpp/include/Optimizer.h
        src/main/cpp/include/PnPsolver.h
        src/main/cpp/include/Frame.h
        src/main/cpp/include/KeyFrameDatabase.h
        src/main/cpp/include/Sim3Solver.h
        src/main/cpp/include/Initializer.h
        src/main/cpp/include/Common.h
        ${MENTHA_CORE_SOURCES}

        # JNI 接口与 IPC 通信层
        src/main/cpp/native-lib.cpp
        src/main/cpp/UIUtils.cpp
        src/main/cpp/Plane.cpp
        src/main/cpp/Matrix.cpp
        )

if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    target_compile_options(MenthaAR_Engine PRIVATE
            $<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:-O3 -g -fno-omit-frame-pointer -fno-strict-aliasing -flto=thin>
            $<$<CONFIG:Debug>:-O2 -g -fno-omit-frame-pointer -fno-strict-aliasing>)
else()
    target_compile_options(MenthaAR_Engine PRIVATE
            $<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:-O3 -g -fno-omit-frame-pointer -fno-strict-aliasing -flto>
            $<$<CONFIG:Debug>:-O2 -g -fno-omit-frame-pointer -fno-strict-aliasing>)
endif()

# LTO 链接选项（Release 与 RelWithDebInfo）
if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    target_link_options(MenthaAR_Engine PRIVATE
            $<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:-flto=thin -O3>)
else()
    target_link_options(MenthaAR_Engine PRIVATE
            $<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:-flto -O3>)
endif()

# 将架构相关编译选项应用到 MenthaAR_Engine（Release 与 RelWithDebInfo）
if(ARCH_SPECIFIC_OPTIMIZATION_FLAGS)
    foreach(opt_flag IN LISTS ARCH_SPECIFIC_OPTIMIZATION_FLAGS)
        target_compile_options(MenthaAR_Engine PRIVATE
            $<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:${opt_flag}>)
    endforeach()
endif()

# mcv 数值文件关闭浮点乘加融合，使矩阵与分解的结果在各平台一致
set_source_files_properties(
        src/main/cpp/mcv/mat.cc
        src/main/cpp/mcv/decomp.cc
        PROPERTIES COMPILE_FLAGS "-ffp-contract=off")

find_library(log-lib log)

target_link_libraries(MenthaAR_Engine
        g2o
        ${log-lib}
        jnigraphics
        EGL
        GLESv1_CM
        )

# Mentha 性能分析器配置
set(MENTHA_DEVELOP_MODE OFF) # ON 启用分析器，OFF 关闭

message(STATUS "Mentha 分析器状态: ${MENTHA_DEVELOP_MODE}")

# 始终包含分析器头文件目录，确保关闭时仍可展开空宏
include_directories(src/main/cpp/profiler)

if(MENTHA_DEVELOP_MODE)
    # 启用分析器时构建对应共享库
    add_library(Mentha_Profiler SHARED
            src/main/cpp/profiler/MenthaProfiler.cpp
            src/main/cpp/profiler/MenthaProfiler.h
    )

    # PUBLIC 保证宏定义传递给链接此库的目标
    target_compile_definitions(Mentha_Profiler PUBLIC MENTHA_DEVELOP_MODE)

    # 应用架构相关编译选项
    if(ARCH_SPECIFIC_OPTIMIZATION_FLAGS)
        foreach(opt_flag IN LISTS ARCH_SPECIFIC_OPTIMIZATION_FLAGS)
            target_compile_options(Mentha_Profiler PRIVATE
                $<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:${opt_flag}>)
        endforeach()
    endif()

    target_link_libraries(Mentha_Profiler ${log-lib})

    # 将分析器库链接到主引擎
    target_link_libraries(MenthaAR_Engine Mentha_Profiler)
endif()