#include "ScriptModule.h"

#include "Input.h"

#include "zen/module.h"
#include "zen/object.h"
#include "zen/value.h"
#include "zen/vm.h"

namespace Radion
{

static int scriptModuleVersion(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)nargs;
    zen::ObjString* version = vm->make_string("0.1.0");
    args[0] = zen::val_obj((zen::Obj*)version);
    return 1;
}

static const zen::NativeReg kRadionFunctions[] = {
    {"version", scriptModuleVersion, 0},
};

static int inputIsKeyDown(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    args[0] = zen::val_bool(nargs >= 1 &&
                            Input::isKeyDown(static_cast<KeyCode>(zen::to_integer(args[0]))));
    return 1;
}

static int inputIsKeyPressed(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    args[0] = zen::val_bool(
        nargs >= 1 && Input::isKeyPressed(static_cast<KeyCode>(zen::to_integer(args[0]))));
    return 1;
}

static int inputIsKeyReleased(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    args[0] = zen::val_bool(
        nargs >= 1 && Input::isKeyReleased(static_cast<KeyCode>(zen::to_integer(args[0]))));
    return 1;
}

static int inputIsKeyUp(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    args[0] = zen::val_bool(nargs >= 1 &&
                            Input::isKeyUp(static_cast<KeyCode>(zen::to_integer(args[0]))));
    return 1;
}

static int inputIsMouseDown(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    args[0] = zen::val_bool(
        nargs >= 1 && Input::isMouseDown(static_cast<MouseButton>(zen::to_integer(args[0]))));
    return 1;
}

static int inputIsMousePressed(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    args[0] = zen::val_bool(
        nargs >= 1 && Input::isMousePressed(static_cast<MouseButton>(zen::to_integer(args[0]))));
    return 1;
}

static int inputIsMouseReleased(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    args[0] = zen::val_bool(
        nargs >= 1 && Input::isMouseReleased(static_cast<MouseButton>(zen::to_integer(args[0]))));
    return 1;
}

static int inputIsMouseUp(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    args[0] = zen::val_bool(
        nargs >= 1 && Input::isMouseUp(static_cast<MouseButton>(zen::to_integer(args[0]))));
    return 1;
}

// Mouse position/delta/wheel cross into script as an (x, y) pair rather than
// a Vec3 instance: Input has nothing to do with runtime/scene's Vec3 class,
// and pulling that dependency in just for two floats would make radion_script
// (which links only radion_core) depend on radion_scene.
static int inputGetMousePosition(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    const glm::vec2 position = Input::getMousePosition();
    args[0] = zen::val_float(position.x);
    args[1] = zen::val_float(position.y);
    return 2;
}

static int inputGetMouseDelta(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    const glm::vec2 delta = Input::getMouseDelta();
    args[0] = zen::val_float(delta.x);
    args[1] = zen::val_float(delta.y);
    return 2;
}

static int inputGetMouseWheelMove(zen::VM* vm, zen::Value* args, int nargs)
{
    (void)vm;
    (void)nargs;
    args[0] = zen::val_float(Input::getMouseWheelMoveV());
    return 1;
}

static void scriptModuleInit(zen::VM* vm)
{
    // VM::resolve_native_globals() (vm.cpp) re-runs every registered lib's
    // init_fn whenever bytecode is loaded, and ScriptCache loads bytecode for
    // every cached script - so without this guard, "Input" and all the KEY_/
    // MOUSE_ constants below would be redefined (a fresh class from def_class,
    // a fresh global from def_global) on every single cache load.
    if (!zen::is_nil(vm->get_global("Input")))
        return;

    auto input = vm->def_class("Input");
    input.method("is_key_down", inputIsKeyDown, 1);
    input.method("is_key_pressed", inputIsKeyPressed, 1);
    input.method("is_key_released", inputIsKeyReleased, 1);
    input.method("is_key_up", inputIsKeyUp, 1);
    input.method("is_mouse_down", inputIsMouseDown, 1);
    input.method("is_mouse_pressed", inputIsMousePressed, 1);
    input.method("is_mouse_released", inputIsMouseReleased, 1);
    input.method("is_mouse_up", inputIsMouseUp, 1);
    input.method("get_mouse_position", inputGetMousePosition, 0);
    input.method("get_mouse_delta", inputGetMouseDelta, 0);
    input.method("get_mouse_wheel_move", inputGetMouseWheelMove, 0);
    zen::ObjClass* inputClass = input.persistent(true).constructable(false).end();
    vm->def_global("Input", vm->make_instance(inputClass));

    const struct
    {
        const char* name;
        KeyCode key;
    } keyConstants[] = {
        {"KEY_A", KEY_A},
        {"KEY_B", KEY_B},
        {"KEY_C", KEY_C},
        {"KEY_D", KEY_D},
        {"KEY_E", KEY_E},
        {"KEY_F", KEY_F},
        {"KEY_G", KEY_G},
        {"KEY_H", KEY_H},
        {"KEY_I", KEY_I},
        {"KEY_J", KEY_J},
        {"KEY_K", KEY_K},
        {"KEY_L", KEY_L},
        {"KEY_M", KEY_M},
        {"KEY_N", KEY_N},
        {"KEY_O", KEY_O},
        {"KEY_P", KEY_P},
        {"KEY_Q", KEY_Q},
        {"KEY_R", KEY_R},
        {"KEY_S", KEY_S},
        {"KEY_T", KEY_T},
        {"KEY_U", KEY_U},
        {"KEY_V", KEY_V},
        {"KEY_W", KEY_W},
        {"KEY_X", KEY_X},
        {"KEY_Y", KEY_Y},
        {"KEY_Z", KEY_Z},
        {"KEY_ZERO", KEY_ZERO},
        {"KEY_ONE", KEY_ONE},
        {"KEY_TWO", KEY_TWO},
        {"KEY_THREE", KEY_THREE},
        {"KEY_FOUR", KEY_FOUR},
        {"KEY_FIVE", KEY_FIVE},
        {"KEY_SIX", KEY_SIX},
        {"KEY_SEVEN", KEY_SEVEN},
        {"KEY_EIGHT", KEY_EIGHT},
        {"KEY_NINE", KEY_NINE},
        {"KEY_SPACE", KEY_SPACE},
        {"KEY_ESCAPE", KEY_ESCAPE},
        {"KEY_ENTER", KEY_ENTER},
        {"KEY_TAB", KEY_TAB},
        {"KEY_BACKSPACE", KEY_BACKSPACE},
        {"KEY_LEFT", KEY_LEFT},
        {"KEY_RIGHT", KEY_RIGHT},
        {"KEY_UP", KEY_UP},
        {"KEY_DOWN", KEY_DOWN},
        {"KEY_LEFT_SHIFT", KEY_LEFT_SHIFT},
        {"KEY_RIGHT_SHIFT", KEY_RIGHT_SHIFT},
        {"KEY_LEFT_CONTROL", KEY_LEFT_CONTROL},
        {"KEY_RIGHT_CONTROL", KEY_RIGHT_CONTROL},
        {"KEY_LEFT_ALT", KEY_LEFT_ALT},
        {"KEY_RIGHT_ALT", KEY_RIGHT_ALT},
        {"KEY_F1", KEY_F1},
        {"KEY_F2", KEY_F2},
        {"KEY_F3", KEY_F3},
        {"KEY_F4", KEY_F4},
        {"KEY_F5", KEY_F5},
        {"KEY_F6", KEY_F6},
        {"KEY_F7", KEY_F7},
        {"KEY_F8", KEY_F8},
        {"KEY_F9", KEY_F9},
        {"KEY_F10", KEY_F10},
        {"KEY_F11", KEY_F11},
        {"KEY_F12", KEY_F12},
    };
    for (const auto& entry : keyConstants)
        vm->def_global(entry.name, zen::val_int(static_cast<int>(entry.key)));

    const struct
    {
        const char* name;
        MouseButton button;
    } mouseConstants[] = {
        {"MOUSE_LEFT", LEFT},
        {"MOUSE_RIGHT", RIGHT},
        {"MOUSE_MIDDLE", MIDDLE},
    };
    for (const auto& entry : mouseConstants)
        vm->def_global(entry.name, zen::val_int(static_cast<int>(entry.button)));
}

static const zen::NativeLib kRadionLib = {
    "radion",
    kRadionFunctions,
    (int)(sizeof(kRadionFunctions) / sizeof(kRadionFunctions[0])),
    nullptr,
    0,
    scriptModuleInit,
};

const zen::NativeLib& ScriptModule::get()
{
    return kRadionLib;
}

} // namespace Radion
