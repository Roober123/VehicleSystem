#include "vehicle_aerodynamics_data.h"

#include "bounded_value.h"

namespace godot {

void VehicleAerodynamicsData::_bind_methods() {
    ClassDB::bind_method(D_METHOD("set_drag_coefficient", "v"), &VehicleAerodynamicsData::set_drag_coefficient);
    ClassDB::bind_method(D_METHOD("get_drag_coefficient"), &VehicleAerodynamicsData::get_drag_coefficient);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "drag_coefficient", PROPERTY_HINT_RANGE, "0.01,2.0,0.01,or_greater"), "set_drag_coefficient", "get_drag_coefficient");

    ClassDB::bind_method(D_METHOD("set_downforce_coefficient", "v"), &VehicleAerodynamicsData::set_downforce_coefficient);
    ClassDB::bind_method(D_METHOD("get_downforce_coefficient"), &VehicleAerodynamicsData::get_downforce_coefficient);
    ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "downforce_coefficient", PROPERTY_HINT_RANGE, "0.0,5.0,0.01,or_greater"), "set_downforce_coefficient", "get_downforce_coefficient");
}

void VehicleAerodynamicsData::set_drag_coefficient(real_t v) { drag_coefficient = bounded(v, real_t{0.0}, real_t{1000.0}, real_t{0.35}); }
real_t VehicleAerodynamicsData::get_drag_coefficient() const { return drag_coefficient; }

void VehicleAerodynamicsData::set_downforce_coefficient(real_t v) { downforce_coefficient = bounded(v, real_t{0.0}, real_t{1000.0}, real_t{0.15}); }
real_t VehicleAerodynamicsData::get_downforce_coefficient() const { return downforce_coefficient; }

} // namespace godot
