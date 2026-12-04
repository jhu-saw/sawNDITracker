// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2017-2024 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2017-11-28

#ifndef _mts_ros_crtk_ndi_bridge_h
#define _mts_ros_crtk_ndi_bridge_h

#include <cisst_ros_crtk/mts_ros_crtk_bridge_provided.h>

class mts_ros_crtk_ndi_bridge: public mts_ros_crtk_bridge_provided
{
    CMN_DECLARE_SERVICES(CMN_NO_DYNAMIC_CREATION, CMN_LOG_ALLOW_DEFAULT);

public:
    inline mts_ros_crtk_ndi_bridge(const std::string & _component_name,
                                   cisst_ral::node_ptr_t _node_handle,
                                   const double _period_in_seconds = 5.0 * cmn_ms):
        mts_ros_crtk_bridge_provided(_component_name, _node_handle, _period_in_seconds)
    {}

    inline ~mts_ros_crtk_ndi_bridge() {}

    /*! Everything needed to bridge the sawNDITracker component */
    void bridge(const std::string & _component_name,
                const std::string & _interface_name,
                const double _publish_period_in_seconds,
                const double _tf_period_in_seconds);
};

CMN_DECLARE_SERVICES_INSTANTIATION(mts_ros_crtk_ndi_bridge);

#endif // _mts_ros_crtk_ndi_bridge_h
