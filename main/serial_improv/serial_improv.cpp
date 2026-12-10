#include "serial_improv.h"

#include "entity_helpers.h"
#include "esphome/components/improv_base/improv_base.h"
#include "esphome/components/improv_serial/improv_serial_component.h"
#include "esphome/core/application.h"
#include "esphome/core/hal.h"

using namespace esphome;

improv_serial::ImprovSerialComponent *improv_serial_component_id;

void serial_improv_init(void)
{
    improv_serial_component_id = new improv_serial::ImprovSerialComponent();
    AppHelper::register_component(improv_serial_component_id);
}
