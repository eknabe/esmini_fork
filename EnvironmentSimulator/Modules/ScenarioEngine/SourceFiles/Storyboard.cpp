/*
 * esmini - Environment Simulator Minimalistic
 * https://github.com/esmini/esmini
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * Copyright (c) partners of Simulation Scenarios
 * https://sites.google.com/view/simulationscenarios
 */

#include "Storyboard.hpp"
#include "CommonMini.hpp"

#include <algorithm>
#include <cmath>

using namespace scenarioengine;

StoryBoardElement* StoryBoardElement::FindChildByName(std::string name)
{
    std::vector<StoryBoardElement*>*          children = GetChildren();
    std::vector<StoryBoardElement*>::iterator it =
        std::find_if(children->begin(), children->end(), [&name](StoryBoardElement* child) { return child->GetName() == name; });
    if (it != children->end())
    {
        return *it;
    }
    return nullptr;
}

std::vector<StoryBoardElement*> StoryBoardElement::FindChildByTypeAndName(ElementType type, std::string name)
{
    std::vector<StoryBoardElement*> elements;

    if (type == element_type_ &&                // types should match
        name.size() <= GetFullPath().size() &&  // size of given name path must not be longer than element full path
        name.size() >= GetName().size())        // size of given name path must not be shorter than element name
    {
        // compare rightmost part of element name with the given name to check
        if (GetFullPath().substr(GetFullPath().size() - name.size()) == name)
        {
            elements.push_back(this);
            return elements;
        }
    }
    else if (type > element_type_)
    {
        for (auto child : *GetChildren())
        {
            std::vector<StoryBoardElement*> elements_tmp = child->FindChildByTypeAndName(type, name);

            if (elements_tmp.size() > 0)
            {
                elements.insert(elements.end(), elements_tmp.begin(), elements_tmp.end());
            }
        }
    }

    return elements;
}

void Story::Print() const
{
    LOG_INFO("Story: {}", GetName());
}

void StoryBoard::Print()
{
    LOG_INFO("Storyboard:");
    for (size_t i = 0; i < story_.size(); i++)
    {
        story_[i]->Print();
    }
}

void StoryBoard::Start(double simTime)
{
    // kick off init actions
    for (auto action : init_.global_action_)
    {
        action->Start(simTime);
    }

    for (auto action : init_.user_defined_action_)
    {
        action->Start(simTime);
    }

    for (auto action : init_.private_action_)
    {
        action->Start(simTime);
    }

    StoryBoardElement::Start(simTime);
}

void StoryBoard::Step(double simTime, double dt)
{
    for (auto action : init_.global_action_)
    {
        // skip update for during ghost restart phases
        if (action->GetCurrentState() == StoryBoardElement::State::RUNNING && !(SE_Env::Inst().GetGhostMode() == GhostMode::RESTARTING))
        {
            action->Step(simTime, dt);
        }
    }

    for (auto action : init_.user_defined_action_)
    {
        // skip update for during ghost restart phases
        if (action->GetCurrentState() == StoryBoardElement::State::RUNNING && !(SE_Env::Inst().GetGhostMode() == GhostMode::RESTARTING))
        {
            action->Step(simTime, dt);
        }
    }

    for (auto action : init_.private_action_)
    {
        if (action->GetCurrentState() == StoryBoardElement::State::RUNNING &&
            // skip update for non ghost objects during ghost restart phases
            !(!action->object_->IsGhost() && SE_Env::Inst().GetGhostMode() == GhostMode::RESTARTING))
        {
            action->Step(simTime, dt);
        }
    }

    StoryBoardElement::Step(simTime, dt);
}

void Maneuver::ConfigureTimeTriggerOptimization()
{
    ordered_time_triggers_ = !event_.empty();
    double previous_time   = std::numeric_limits<double>::lowest();
    double previous_bound  = std::numeric_limits<double>::lowest();
    for (auto event : event_)
    {
        Trigger* trigger = event->start_trigger_;
        if (!trigger || event->stop_trigger_ || trigger->conditionGroup_.size() != 1 || trigger->conditionGroup_[0]->condition_.size() != 1)
        {
            ordered_time_triggers_ = false;
            break;
        }

        OSCCondition* condition = trigger->conditionGroup_[0]->condition_[0];
        if (condition->base_type_ != OSCCondition::ConditionType::BY_VALUE ||
            static_cast<TrigByValue*>(condition)->type_ != TrigByValue::Type::SIMULATION_TIME || condition->delay_ != 0.0 ||
            condition->edge_ != OSCCondition::ConditionEdge::NONE)
        {
            ordered_time_triggers_ = false;
            break;
        }

        auto time_condition = static_cast<TrigBySimulationTime*>(condition);
        // Mixed > and >= rules must also preserve order within the comparison tolerance.
        double bound = time_condition->value_ + (time_condition->rule_ == Rule::GREATER_THAN ? SMALL_NUMBER : -SMALL_NUMBER);
        if ((time_condition->rule_ != Rule::GREATER_THAN && time_condition->rule_ != Rule::GREATER_OR_EQUAL) ||
            !std::isfinite(time_condition->value_) || time_condition->value_ <= previous_time || bound <= previous_bound)
        {
            ordered_time_triggers_ = false;
            break;
        }
        previous_time  = time_condition->value_;
        previous_bound = bound;
    }

    active_events_.clear();
    if (ordered_time_triggers_)
    {
        for (size_t i = 0; i < event_.size(); i++)
        {
            event_[i]->maneuver_index_ = i;
            if (std::any_of(event_[i]->action_.begin(),
                            event_[i]->action_.end(),
                            [](OSCAction* action) { return action->GetCurrentState() == State::RUNNING; }))
            {
                active_events_.insert(i);
            }
        }
        LOG_INFO("Maneuver {} (with {} events) qualified for time trigger optimization", GetName(), event_.size());
    }

    ResetTimeTriggerIndex();
}

void Maneuver::ResetTimeTriggerIndex()
{
    next_event_ = 0;
}

void Maneuver::Reset(State state)
{
    ResetTimeTriggerIndex();
    active_events_.clear();
    last_trigger_time_   = std::numeric_limits<double>::lowest();
    resume_trigger_time_ = std::numeric_limits<double>::lowest();
    StoryBoardElement::Reset(state);
}

void Maneuver::RegisterActiveEvent(Event* event)
{
    if (ordered_time_triggers_)
    {
        active_events_.insert(event->maneuver_index_);
    }
}

void Maneuver::UnregisterActiveEvent(Event* event)
{
    if (ordered_time_triggers_)
    {
        active_events_.erase(event->maneuver_index_);
    }
}

void Maneuver::Step(double simTime, double dt)
{
    if (!ordered_time_triggers_)
    {
        StoryBoardElement::Step(simTime, dt);
        return;
    }

    if (GetCurrentState() == State::RUNNING)
    {
        auto it = active_events_.begin();
        while (it != active_events_.end())
        {
            size_t index = *it;
            Event* event = event_[index];
            if (std::any_of(event->action_.begin(),
                            event->action_.end(),
                            [](OSCAction* action) { return action->GetCurrentState() == State::RUNNING; }))
            {
                event->Step(simTime, dt);
            }
            else
            {
                active_events_.erase(index);
            }
            // Stepping an action can reset or restart the maneuver and change the set.
            it = active_events_.upper_bound(index);
        }
    }
}

void Maneuver::EvalTriggers(double simTime)
{
    if (!ordered_time_triggers_ || GetCurrentState() != State::RUNNING || start_trigger_ || stop_trigger_)
    {
        StoryBoardElement::EvalTriggers(simTime);
        return;
    }

    if (simTime < last_trigger_time_)
    {
        ResetTimeTriggerIndex();
        for (auto event : event_)
        {
            auto condition = static_cast<TrigBySimulationTime*>(event->start_trigger_->conditionGroup_[0]->condition_[0]);
            if (event->GetCurrentState() == State::RUNNING && !condition->CheckCondition(simTime))
            {
                // Rewinding can leave running events beyond the first future standby event.
                resume_trigger_time_ = std::max(resume_trigger_time_, last_trigger_time_);
                break;
            }
        }
        last_trigger_time_ = simTime;
        // Record false values after rewind, including conditions whose earlier starts were rejected.
        StoryBoardElement::EvalTriggers(simTime);
        return;
    }
    last_trigger_time_ = simTime;
    if (simTime < resume_trigger_time_)
    {
        StoryBoardElement::EvalTriggers(simTime);
        return;
    }

    while (next_event_ < event_.size() && event_[next_event_]->GetCurrentState() == State::COMPLETE)
    {
        next_event_++;
    }
    for (size_t i = next_event_; i < event_.size(); i++)
    {
        Event* event = event_[i];
        if (event->GetCurrentState() == State::STANDBY)
        {
            auto condition = static_cast<TrigBySimulationTime*>(event->start_trigger_->conditionGroup_[0]->condition_[0]);
            if (!condition->CheckCondition(simTime))
            {
                break;
            }
        }
        event->EvalTriggers(simTime);
    }
}

void Event::Reset(State state)
{
    if (parent_)
    {
        auto maneuver = static_cast<Maneuver*>(parent_);
        maneuver->ResetTimeTriggerIndex();
        maneuver->UnregisterActiveEvent(this);
    }
    StoryBoardElement::Reset(state);
    if (parent_ && state == State::RUNNING && !action_.empty())
    {
        static_cast<Maneuver*>(parent_)->RegisterActiveEvent(this);
    }
}

void Event::Start(double simTime)
{
    double adjustedTime = simTime;

    // Check priority
    Maneuver* maneuver    = static_cast<Maneuver*>(parent_);
    bool      start_event = false;
    if (priority_ == Event::Priority::OVERWRITE)
    {
        // Activate trigged event
        if (GetCurrentState() == StoryBoardElement::State::RUNNING)
        {
            LOG_WARN("Event already running, can't overwrite itself ({}) - skip trig", GetName());
        }
        else
        {
            for (auto tmp_event : maneuver->event_)
            {
                if (tmp_event != this && tmp_event->GetCurrentState() == StoryBoardElement::State::RUNNING)
                {
                    tmp_event->End();
                    LOG_INFO("Event {} ended, overwritten by event {}", tmp_event->GetName(), GetName());
                }
            }
            start_event = true;
        }
    }
    else if (priority_ == Event::Priority::SKIP)
    {
        if (maneuver->AnyChildRunning())
        {
            LOG_WARN("Some event is already running within the maneuver {}, skipping trigged {}", maneuver->GetName(), GetName());
        }
        else
        {
            start_event = true;
        }
    }
    else if (priority_ == Event::Priority::PARALLEL)
    {
        start_event = true;

        // Don't care if any other action is ongoing, launch anyway
        if (GetCurrentState() == StoryBoardElement::State::RUNNING)
        {
            LOG_WARN("Event {} already running, trigger ignored", GetName());
            start_event = false;
        }
        else if (maneuver->AnyChildRunning())
        {
            LOG_INFO("Other events ongoing, {} will run in parallel", GetName());
        }
    }
    else
    {
        LOG_WARN("Unknown event priority: {}", priority_);
    }

    if (!start_event)
    {
        return;
    }

    StoryBoardElement::Start(adjustedTime);

    if (GetCurrentState() != State::RUNNING)
    {
        return;
    }

    if (action_.size() == 0)
    {
        StoryBoardElement::End();
        return;
    }

    for (size_t i = 0; i < action_.size(); i++)
    {
        // Terminate any ongoing action on same object and domain
        if (action_[i]->GetBaseType() == OSCAction::BaseType::PRIVATE)
        {
            OSCPrivateAction* pa  = static_cast<OSCPrivateAction*>(action_[i]);
            Object*           obj = pa->object_;
            if (obj != nullptr)
            {
                // First check init actions
                for (size_t j = 0; j < obj->initActions_.size(); j++)
                {
                    if (obj->initActions_[j]->GetBaseType() == OSCAction::BaseType::PRIVATE &&
                        obj->initActions_[j]->GetCurrentState() == StoryBoardElement::State::RUNNING)
                    {
                        if (static_cast<int>(obj->initActions_[j]->GetDomains()) & static_cast<int>(pa->GetDomains()))
                        {
                            if (static_cast<int>(obj->initActions_[j]->GetDomains()) & (static_cast<int>(ControlDomainMasks::DOMAIN_MASK_LIGHT)))
                            {
                                LightStateAction* action2 = static_cast<LightStateAction*>(obj->initActions_[j]);
                                LightStateAction* action1 = static_cast<LightStateAction*>(pa);

                                if (action1->action_type_ == action2->action_type_ && action1->CheckConflictingLights(action2->GetVehicleLightType()))
                                {
                                    // LightType overlap, at least one light type in common. Terminate old action.
                                    auto light_type = action2->GetVehicleLightType();
                                    if (light_type != Object::VehicleLightType::UNDEFINED)
                                    {
                                        LOG_WARN("Stopping object {} {} on conflicting {} light(s)",
                                                 obj->GetName(),
                                                 action2->GetName(),
                                                 obj->vehLghtStsList[static_cast<int>(light_type)].LightType2Str(action2->GetVehicleLightType()));
                                    }
                                    action2->End();
                                }
                            }
                            else
                            {
                                // Domains overlap, at least one domain in common. Terminate old action.
                                LOG_WARN("Stopping {} on conflicting {} domain(s)",
                                         obj->initActions_[j]->GetName(),
                                         ControlDomainMask2Str(obj->initActions_[j]->GetDomains()));
                                obj->initActions_[j]->End();
                            }
                        }
                    }
                }

                // Then check Storyboard event actions
                for (size_t j = 0; j < pa->object_->objectEvents_.size(); j++)
                {
                    for (size_t k = 0; k < obj->objectEvents_[j]->action_.size(); k++)
                    {
                        // Make sure the object's action is of private type
                        if (obj->objectEvents_[j]->action_[k]->GetBaseType() != OSCAction::BaseType::PRIVATE)
                        {
                            continue;
                        }

                        OSCPrivateAction* pa2 = static_cast<OSCPrivateAction*>(obj->objectEvents_[j]->action_[k]);
                        if (pa2 != pa && pa2->object_->GetId() == pa->object_->GetId() &&
                            pa2->GetCurrentState() == StoryBoardElement::State::RUNNING && pa2->GetBaseType() == OSCAction::BaseType::PRIVATE &&
                            static_cast<int>(pa2->GetDomains()) & static_cast<int>(pa->GetDomains()))
                        {
                            if (static_cast<int>(pa2->GetDomains()) & (static_cast<int>(ControlDomainMasks::DOMAIN_MASK_LIGHT)))
                            {
                                LightStateAction* action2 = static_cast<LightStateAction*>(pa2);
                                LightStateAction* action1 = static_cast<LightStateAction*>(pa);

                                if (action1->action_type_ == action2->action_type_ && action1->CheckConflictingLights(action2->GetVehicleLightType()))
                                {
                                    // LightType overlap, at least one light type in common. Terminate old action.
                                    auto light_type = action2->GetVehicleLightType();
                                    if (light_type != Object::VehicleLightType::UNDEFINED)
                                    {
                                        LOG_WARN("Stopping object {} {} on conflicting {} light(s)",
                                                 obj->GetName(),
                                                 action2->GetName(),
                                                 obj->vehLghtStsList[static_cast<int>(light_type)].LightType2Str(action2->GetVehicleLightType()));
                                    }
                                    action2->End();
                                }
                            }
                            else
                            {
                                // Domains overlap, at least one domain in common. Terminate old action.
                                LOG_WARN("Stopping object {} {} on conflicting {} domain(s)",
                                         obj->GetName(),
                                         pa2->GetName(),
                                         ControlDomainMask2Str(pa2->GetDomains()));
                                pa2->End();
                            }
                        }
                    }
                }
            }
        }

        // Restart actions
        action_[i]->Start(adjustedTime);

        if (action_[i]->GetBaseType() == OSCAction::BaseType::PRIVATE)
        {
            // When using a TeleportAction for the Ghost-vehicle, we need to set back the starting simTime for other Actions in the same Event.
            // This is an easy solution. A nicer one could be to access ScenarioEngines getSimulationTime() when calling action Start.
            OSCAction*        action = action_[i];
            OSCPrivateAction* pa     = static_cast<OSCPrivateAction*>(action);
            if (pa->object_->IsGhost() && pa->action_type_ == OSCPrivateAction::ActionType::TELEPORT)
            {
                adjustedTime = simTime - pa->object_->GetHeadstartTime();
            }
        }
    }

    if (parent_ && std::any_of(action_.begin(), action_.end(), [](OSCAction* action) { return action->GetCurrentState() == State::RUNNING; }))
    {
        static_cast<Maneuver*>(parent_)->RegisterActiveEvent(this);
    }
}

void Event::Step(double simTime, double dt)
{
    for (auto action : action_)
    {
        if (action->GetCurrentState() == StoryBoardElement::State::RUNNING)
        {
            bool is_private_ghost = [&]()
            {
                if (action->GetBaseType() == OSCAction::BaseType::PRIVATE)
                {
                    return (static_cast<OSCPrivateAction*>(action)->object_->IsGhost());
                }

                return false;
            }();
            if (SE_Env::Inst().GetGhostMode() != GhostMode::RESTARTING || is_private_ghost)
            {
                if (SE_Env::Inst().GetGhostMode() == GhostMode::RESTART && is_private_ghost)
                {
                    // The very step during which the ghost is restarting the
                    // simulation time has not yet been adjusted (need to keep
                    // same simulation time all actions throughout the step)
                    // special case for the restarting ghost, which needs the adjusted time
                    action->Step(simTime - SE_Env::Inst().GetGhostHeadstart(), dt);
                }
                else
                {
                    action->Step(simTime, dt);
                }
            }
        }
    }
}
