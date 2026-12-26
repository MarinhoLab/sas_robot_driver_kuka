//Modified from the LBRJointSineOverlayApp by Kuka.
//Author: Murilo M. Marinho
//Email: murilo.marinho@manchester.ac.uk
/**

The following license terms and conditions apply, unless a redistribution
agreement or other license is obtained by KUKA Deutschland GmbH, Augsburg, Germany.

SCOPE

The software �KUKA Sunrise.Connectivity FRI Client SDK� is targeted to work in
conjunction with the �KUKA Sunrise.Connectivity FastRobotInterface� toolkit.
In the following, the term �software� refers to all material directly
belonging to the provided SDK �Software development kit�, particularly source
code, libraries, binaries, manuals and technical documentation.

COPYRIGHT

All Rights Reserved
Copyright (C)  2014-2018 
KUKA Deutschland GmbH
Augsburg, Germany

LICENSE 

Redistribution and use of the software in source and binary forms, with or
without modification, are permitted provided that the following conditions are
met:
a) The software is used in conjunction with KUKA products only. 
b) Redistributions of source code must retain the above copyright notice, this
list of conditions and the disclaimer.
c) Redistributions in binary form must reproduce the above copyright notice,
this list of conditions and the disclaimer in the documentation and/or other
materials provided with the distribution. Altered source code of the
redistribution must be made available upon request with the distribution.
d) Modification and contributions to the original software provided by KUKA
must be clearly marked and the authorship must be stated.
e) Neither the name of KUKA nor the trademarks owned by KUKA may be used to
endorse or promote products derived from this software without specific prior
written permission.

DISCLAIMER OF WARRANTY

The Software is provided "AS IS" and "WITH ALL FAULTS," without warranty of
any kind, including without limitation the warranties of merchantability,
fitness for a particular purpose and non-infringement. 
KUKA makes no warranty that the Software is free of defects or is suitable for
any particular purpose. In no event shall KUKA be responsible for loss or
damages arising from the installation or use of the Software, including but
not limited to any indirect, punitive, special, incidental or consequential
damages of any character including, without limitation, damages for loss of
goodwill, work stoppage, computer failure or malfunction, or any and all other
commercial damages or losses. 
The entire risk to the quality and performance of the Software is not borne by
KUKA. Should the Software prove defective, KUKA is not liable for the entire
cost of any service and repair.



\file
\version {1.16}
*/
#ifndef KUKA_FRI_LBR_JOINT_COMMAND_OVERLAY_CLIENT_H
#define KUKA_FRI_LBR_JOINT_COMMAND_OVERLAY_CLIENT_H

#include "friLBRClient.h"
#include <atomic>
#include <marinholab/sas/core/sas_shutdown_signaler.hpp>
#include <memory>
#include <vector>
#include <functional>
#include <mutex>
#include <Eigen/Core>

/**
 * \brief Test client that can overlay interpolator joint positions with sine waves.
 */
class LBRJointCommandOverlayClient : public KUKA::FRI::LBRClient
{
public:
    LBRJointCommandOverlayClient() = default;

    ~LBRJointCommandOverlayClient() override;

    /**
    * \brief Callback for FRI state changes.
    * 
    * @param oldState
    * @param newState
    */
    void onStateChange(KUKA::FRI::ESessionState oldState, KUKA::FRI::ESessionState newState) override;

    /**
    * \brief Callback for the FRI state 'Commanding Active'.
    */
    void command() override;

    Eigen::VectorXd get_measured_joint_values() const;
    Eigen::VectorXd get_measured_joint_torques() const;

    using UpdateCallbackFunctionType = std::function<void(const std::vector<double>&)>;
    void set_target_joint_values(const Eigen::VectorXd& q);

private:
    double _offset{};  //!< offset for current interpolation step
    std::vector<double> measured_joint_values_;
    mutable std::mutex mutex_measured_joint_values_;

    std::vector<double> previous_target_joint_values_;
    std::vector<double> target_joint_values_;
    mutable std::mutex mutex_target_joint_values_;

    std::vector<double> measured_joint_torques_;
    mutable std::mutex mutex_measured_joint_torques_;
};

int communication_thread_loop(const std::shared_ptr<LBRJointCommandOverlayClient>& trafo_client,
                              const std::shared_ptr<marinholab::sas::core::ShutdownSignaler>& shutdown_signaler,
                              std::atomic_bool* connection_established);

#endif  // KUKA_FRI_LBR_JOINT_COMMAND_OVERLAY_CLIENT_H
