#include "common.h"
#include "vec.h"
#include "rlgl.h"

#if defined(PLATFORM_WEB)
#include <emscripten/emscripten.h>
#endif

#include <functional>

float angle_wrap(float x)
{
    float d = fmod(x + M_PI, 2 * M_PI);
    if (d < 0) { d += 2 * M_PI; }
    return d - M_PI;
}

float angle_sub(float x, float y)
{
    return angle_wrap(x - y);
}

vec2 damper_exact(vec2 x, vec2 g, float halflife, float dt, float eps=1e-5f)
{
    return lerp(x, g, 1.0f - fast_negexp((0.69314718056f * dt) / (halflife + eps)));
}

void simple_spring_damper_exact(
    vec2& x, 
    vec2& v, 
    vec2 x_goal, 
    float halflife, 
    float dt)
{
    float y = halflife_to_damping(halflife) / 2.0f;	
    vec2 j0 = x - x_goal;
    vec2 j1 = v + j0*y;
    float eydt = fast_negexp(y*dt);

    x = eydt*(j0 + j1*dt) + x_goal;
    v = eydt*(v - j1*y*dt);
}

void simple_spring_damper_angle(
    float& x, 
    float& v, 
    float x_goal, 
    float halflife, 
    float dt)
{
    float y = halflife_to_damping(halflife) / 2.0f;	
    float j0 = angle_sub(x, x_goal);
    float j1 = v + j0*y;
    float eydt = fast_negexp(y*dt);

    x = angle_wrap(eydt*(j0 + j1*dt) + x_goal);
    v = eydt*(v - j1*y*dt);
}

void double_spring_damper_angle(
    float& x, 
    float& v, 
    float& xi,
    float& vi,
    float x_goal,
    float halflife, 
    float dt)
{
    simple_spring_damper_angle(xi, vi, x_goal, 0.5f * halflife, dt);
    simple_spring_damper_angle(x, v, xi, 0.5f * halflife, dt);
}

//////////////////////

enum
{
    HISTORY_NUM = 60
};

vec2 pos_future[HISTORY_NUM];
float rot_future[HISTORY_NUM];

vec2 pos_history[HISTORY_NUM];
vec2 vel_history[HISTORY_NUM];
vec2 vel_imm_history[HISTORY_NUM];
vec2 acc_history[HISTORY_NUM];
float rot_history[HISTORY_NUM];
float ang_history[HISTORY_NUM];

void push_history(vec2* history, vec2 value)
{
    for (int i = 0; i < HISTORY_NUM - 1; i++)
    {
        history[i] = history[i + 1];
    }
    history[HISTORY_NUM - 1] = value;
}

void push_history(float* history, float value)
{
    for (int i = 0; i < HISTORY_NUM - 1; i++)
    {
        history[i] = history[i + 1];
    }
    history[HISTORY_NUM - 1] = value;
}

//////////////////////

/*
struct movementstate
{
    vec2 pos;
    vec2 vel;
};

struct movementstate
{
    vec2 pos;
    vec2 vel;
    vec2 acc;
    vec2 vel_imm;
};
*/

struct movementstate
{
    vec2 pos;
    vec2 vel;
    vec2 acc;
    vec2 vel_imm;

    float rot = 0.0f;
    float ang = 0.0f;
    float rot_imm = 0.0;
    float ang_imm = 0.0;
};

/*
struct movementparams
{
    float max_speed = 300.0f;    // pixels/second
    float acceleration = 700.0f; // pixels/second^2
    float deceleration = 900.0f; // pixels/second^2
};

struct movementparams
{
    float max_speed = 300.0f;    // pixels/second
    float acceleration = 700.0f; // pixels/second^2
    float deceleration = 900.0f; // pixels/second^2
    
    float directional_acceleration = 0.0f; // if to apply acceleration directionally
};

struct movementparams
{
    float max_speed = 300.0f;    // pixels/second
    float acceleration = 700.0f; // pixels/second^2
    float deceleration = 900.0f; // pixels/second^2
    
    float directional_acceleration = 0.0f; // if to apply acceleration directionally
    float turn_strength = 0.0f;
};

struct movementparams
{
    float max_speed = 300.0f;    // pixels/second
    float acceleration = 700.0f; // pixels/second^2
    float deceleration = 900.0f; // pixels/second^2
    
    float directional_acceleration = 0.0f; // if to apply acceleration directionally
    float turn_strength = 0.0f;
    
    float acceleration_halflife = 0.0f;
    float deceleration_halflife = 0.0f;
    float acceleration_compensation = 0.0f;
    float deceleration_compensation = 0.0f;
};
*/

struct movementparams
{
    float acceleration = 800.0f; // pixels/second^2
    float deceleration = 1400.0f; // pixels/second^2
    
    float directional_acceleration = 0.0f; // if to apply acceleration directionally
    float turn_strength = 1.0f;
    
    float acceleration_halflife = 0.1f;
    float deceleration_halflife = 0.05f;
    float acceleration_compensation = 1.0f;
    float deceleration_compensation = 0.0f;
    
    float rotation_halflife = 0.15f;
    bool rotation_double_spring = true;
};

//////////////////////

/*
void update_movement(
    movementstate& state, 
    vec2 desired_vel, 
    float dt, 
    const movementparams& params)
{
    // Compute the velocity difference between the current and target
    vec2 vel_diff = desired_vel - state.vel;
    
    // Check if we are meant to be accelerating or decelerating
    bool is_accelerating = length(desired_vel) + 1e-4f > length(state.vel);
    
    // Compute the desired acceleration magnitude
    float acc_mag = is_accelerating ? params.acceleration : params.deceleration;
    
    // Compute minimum acceleration required to take us toward target velocity
    vec2 acc = length(vel_diff) < acc_mag * dt ?
        vel_diff / dt : 
        acc_mag * normalize(vel_diff);
    
    // Integrate acceleration to update velocity
    state.vel = state.vel + dt * acc;

    // Integrate velocity to update position
    state.pos = state.pos + dt * state.vel;
}
*/

/*
void update_movement(
    movementstate& state, 
    vec2 desired_vel, 
    float dt, 
    const movementparams& params)
{
    // Get the previous velocity magnitude
    float prev_vel_mag = length(state.vel);

    // Compute the velocity difference between the current and target
    vec2 vel_diff = desired_vel - state.vel;
 
    // Check if we are meant to be accelerating or decelerating
    bool is_accelerating = length(desired_vel) + 1e-4f > length(state.vel);
    
    // Compute acceleration magnitudes
    float lateral_acc_mag = is_accelerating ? (1.0f - params.directional_acceleration) * params.acceleration : params.deceleration;
	float directional_acc_mag = is_accelerating ? params.directional_acceleration * params.acceleration : 0.0f;
    
    // Compute lateral acceleration 
    vec2 lateral_acc = length(vel_diff) < lateral_acc_mag * dt ?
        vel_diff / dt : 
        lateral_acc_mag * normalize(vel_diff);
    
    // Compute directional acceleration
    vec2 directional_acc = length(desired_vel) > 1e-8f ?
        directional_acc_mag * normalize(desired_vel) : vec2();
    
    // Find the combined acceleration
    vec2 acc = lateral_acc + directional_acc; 
    
    // Integrate acceleration to update velocity
    state.vel = dot(vel_diff, acc * dt) < dot(vel_diff, vel_diff) ? state.vel + dt * acc : desired_vel;
    
    // Clamp the velocity magnitude to the max of the desired velocity and the previous
    float max_vel_mag = max(prev_vel_mag, length(desired_vel));
	state.vel = length(state.vel) > max_vel_mag ? normalize(state.vel, 1e-8f) * max_vel_mag : state.vel;

    // Integrate velocity to update position
    state.pos = state.pos + dt * state.vel;
}
*/

/*
void update_movement(
    movementstate& state, 
    vec2 desired_vel, 
    float dt, 
    const movementparams& params)
{
    // Pull the velocity direction toward the desired velocity direction
    if (params.turn_strength > 1e-8f && length(desired_vel) > 1e-8f)
    {
        state.vel = damper_exact(
            state.vel,
            length(state.vel) * normalize(desired_vel),
            1.0f / params.turn_strength,
            dt);
    }
    
    // Get the previous velocity magnitude
    float prev_vel_mag = length(state.vel);

    // Compute the velocity difference between the current and target
    vec2 vel_diff = desired_vel - state.vel;
 
    // Check if we are meant to be accelerating or decelerating
    bool is_accelerating = length(desired_vel) + 1e-4f > length(state.vel);
    
    // Compute acceleration magnitudes
    float lateral_acc_mag = is_accelerating ? (1.0f - params.directional_acceleration) * params.acceleration : params.deceleration;
	float directional_acc_mag = is_accelerating ? params.directional_acceleration * params.acceleration : 0.0f;
    
    // Compute lateral acceleration 
    vec2 lateral_acc = length(vel_diff) < lateral_acc_mag * dt ?
        vel_diff / dt : 
        lateral_acc_mag * normalize(vel_diff);
    
    // Compute directional acceleration
    vec2 directional_acc = length(desired_vel) > 1e-8f ?
        directional_acc_mag * normalize(desired_vel) : vec2();
    
    // Find the combined acceleration
    vec2 acc = lateral_acc + directional_acc; 
    
    // Integrate acceleration to update velocity
    state.vel = dot(vel_diff, acc * dt) < dot(vel_diff, vel_diff) ? state.vel + dt * acc : desired_vel;
    
    // Clamp the velocity magnitude to the max of the desired velocity and the previous
    float max_vel_mag = max(prev_vel_mag, length(desired_vel));
	state.vel = length(state.vel) > max_vel_mag ? normalize(state.vel, 1e-8f) * max_vel_mag : state.vel;

    // Integrate velocity to update position
    state.pos = state.pos + dt * state.vel;
}
*/

/*
void update_movement(
    movementstate& state, 
    vec2 desired_vel, 
    float dt, 
    const movementparams& params)
{
    // Pull the velocity direction toward the desired velocity direction
    if (params.turn_strength > 1e-8f && length(desired_vel) > 1e-8f)
    {
        state.vel_imm = damper_exact(
            state.vel_imm,
            length(state.vel_imm) * normalize(desired_vel),
            1.0f / params.turn_strength,
            dt);
    }
    
    // Compute the velocity difference between the current and target
    vec2 vel_diff = desired_vel - state.vel_imm;
 
    // Check if we are meant to be accelerating or decelerating
    bool is_accelerating = length(desired_vel) + 1e-4f > length(state.vel_imm);
    
    // Compute acceleration magnitudes
    float lateral_acc_mag = is_accelerating ? (1.0f - params.directional_acceleration) * params.acceleration : params.deceleration;
	float directional_acc_mag = is_accelerating ? params.directional_acceleration * params.acceleration : 0.0f;
    
    // Compute lateral acceleration 
    vec2 lateral_acc = length(vel_diff) < lateral_acc_mag * dt ?
        vel_diff / dt : 
        lateral_acc_mag * normalize(vel_diff);
    
    // Compute directional acceleration
    vec2 directional_acc = length(desired_vel) > 1e-8f ?
        directional_acc_mag * normalize(desired_vel) : vec2();
    
    // Find the combined acceleration
    vec2 acc = lateral_acc + directional_acc; 
    
    // Velocity half-life and compensation
    float vel_halflife = is_accelerating ? params.acceleration_halflife : params.deceleration_halflife;
    float compensation = is_accelerating ? params.acceleration_compensation : params.deceleration_compensation;
    
    // Find the time to track into the future
    float lag = dt + compensation * halflife_to_lag(vel_halflife);
    
    // Compute the next velocity plus the tracking velocity
    vec2 next_vel = dot(vel_diff, acc * dt) < dot(vel_diff, vel_diff) ? state.vel_imm + dt * acc : desired_vel;
    vec2 track_vel = dot(vel_diff, acc * lag) < dot(vel_diff, vel_diff) ? state.vel_imm + lag * acc : desired_vel;
    
    // Clamp the velocity magnitude to the max of the desired velocity and the previous
    float max_vel_mag = max(length(state.vel_imm), length(desired_vel));
	next_vel = length(next_vel) > max_vel_mag ? normalize(next_vel, 1e-8f) * max_vel_mag : next_vel;
	track_vel = length(track_vel) > max_vel_mag ? normalize(track_vel, 1e-8f) * max_vel_mag : track_vel;

    // Update the actual velocity
    simple_spring_damper_exact(state.vel, state.acc, track_vel, vel_halflife, dt);
    
    // Update the intermediate velocity
    state.vel_imm = next_vel;

    // Integrate velocity to update position
    state.pos = state.pos + dt * state.vel;
}
*/


void update_movement(
    movementstate& state, 
    vec2 desired_vel, 
    float desired_rot, 
    float dt, 
    const movementparams& params)
{
    // Pull the velocity direction toward the desired velocity direction
    if (params.turn_strength > 1e-8f && length(desired_vel) > 1e-8f)
    {
        state.vel_imm = damper_exact(
            state.vel_imm,
            length(state.vel_imm) * normalize(desired_vel),
            1.0f / params.turn_strength,
            dt);
    }
    
    // Compute the velocity difference between the current and target
    vec2 vel_diff = desired_vel - state.vel_imm;
 
    // Check if we are meant to be accelerating or decelerating
    bool is_accelerating = 1.01 * length(desired_vel) > length(state.vel_imm);
    
    // Compute acceleration magnitudes
    float lateral_acc_mag = is_accelerating ? (1.0f - params.directional_acceleration) * params.acceleration : params.deceleration;
	float directional_acc_mag = is_accelerating ? params.directional_acceleration * params.acceleration : 0.0f;
    
    // Compute lateral acceleration 
    vec2 lateral_acc = length(vel_diff) < lateral_acc_mag * dt ?
        vel_diff / dt : 
        lateral_acc_mag * normalize(vel_diff);
    
    // Compute directional acceleration
    vec2 directional_acc = length(desired_vel) > 1e-8f ?
        directional_acc_mag * normalize(desired_vel) : vec2();
    
    // Find the combined acceleration
    vec2 acc = lateral_acc + directional_acc; 
    
    // Velocity half-life and compensation
    float vel_halflife = is_accelerating ? params.acceleration_halflife : params.deceleration_halflife;
    float compensation = is_accelerating ? params.acceleration_compensation : params.deceleration_compensation;
    
    // Find the time to track into the future
    float lag = dt + compensation * halflife_to_lag(vel_halflife);
    
    // Compute the next velocity plus the tracking velocity
    vec2 next_vel = dot(vel_diff, acc * dt) < dot(vel_diff, vel_diff) ? state.vel_imm + dt * acc : desired_vel;
    vec2 track_vel = dot(vel_diff, acc * lag) < dot(vel_diff, vel_diff) ? state.vel_imm + lag * acc : desired_vel;
    
    // Clamp the velocity magnitude to the max of the desired velocity and the previous
    float max_vel_mag = max(length(state.vel_imm), length(desired_vel));
	next_vel = length(next_vel) > max_vel_mag ? normalize(next_vel, 1e-8f) * max_vel_mag : next_vel;
	track_vel = length(track_vel) > max_vel_mag ? normalize(track_vel, 1e-8f) * max_vel_mag : track_vel;

    // Update the actual velocity
    simple_spring_damper_exact(state.vel, state.acc, track_vel, vel_halflife, dt);
    
    // Update the intermediate velocity
    state.vel_imm = next_vel;

    // Integrate velocity to update position
    state.pos = state.pos + dt * state.vel;
    
    // Update Rotation either using double or single spring
    if (params.rotation_double_spring)
    {
        double_spring_damper_angle(
            state.rot, state.ang,
            state.rot_imm, state.ang_imm,
            desired_rot, 
            params.rotation_halflife,
            dt);
    }
    else
    {
        simple_spring_damper_angle(
            state.rot, state.ang,
            desired_rot, 
            params.rotation_halflife,
            dt);
    }
}

//////////////////////

void DrawHistoryGraph(vec2* history, Rectangle rectangle, const float ymin, float ymax, Color color)
{    
    for (int i = 0; i < HISTORY_NUM - 1; i++)
    {
        Vector2 p0 = (Vector2){ 
            rectangle.x + rectangle.width * (((float)(i + 0)) / HISTORY_NUM), 
            rectangle.y + rectangle.height * (1.0f - (length(history[i + 0]) - ymin) / (ymax - ymin)) };
        
        Vector2 p1 = (Vector2){
            rectangle.x + rectangle.width * (((float)(i + 1)) / HISTORY_NUM), 
            rectangle.y + rectangle.height * (1.0f - (length(history[i + 1]) - ymin) / (ymax - ymin)) };
        
        p0.y = clamp(p0.y, rectangle.y, rectangle.y + rectangle.height);
        p1.y = clamp(p1.y, rectangle.y, rectangle.y + rectangle.height);
        
        DrawLineV(p0, p1, color);
    }
}

void DrawHistoryGraph(float* history, Rectangle rectangle, const float ymin, float ymax, Color color)
{
    for (int i = 0; i < HISTORY_NUM - 1; i++)
    {
        Vector2 p0 = (Vector2){ 
            rectangle.x + rectangle.width * (((float)(i + 0)) / HISTORY_NUM), 
            rectangle.y + rectangle.height * (1.0f - (fabsf(history[i + 0]) - ymin) / (ymax - ymin)) };
        
        Vector2 p1 = (Vector2){
            rectangle.x + rectangle.width * (((float)(i + 1)) / HISTORY_NUM), 
            rectangle.y + rectangle.height * (1.0f - (fabsf(history[i + 1]) - ymin) / (ymax - ymin)) };
        
        p0.y = clamp(p0.y, rectangle.y, rectangle.y + rectangle.height);
        p1.y = clamp(p1.y, rectangle.y, rectangle.y + rectangle.height);
        
        DrawLineV(p0, p1, color);
    }
}

void update_callback(void* args)
{
    ((std::function<void()>*)args)->operator()();
}

int main(void)
{
    // Presets
    
    movementparams preset_realistic;
    
    movementparams preset_icy;
    preset_icy.directional_acceleration = 1.0f;
    preset_icy.rotation_halflife = 0.25;
    preset_icy.acceleration = 600.0f;
    preset_icy.deceleration = 300.0f;
    preset_icy.turn_strength = 0.0f;
    preset_icy.acceleration_halflife = 0.1f;
    preset_icy.deceleration_halflife = 0.1f;
    preset_icy.acceleration_compensation = 1.0f;
    preset_icy.deceleration_compensation = 1.0f;
    
    movementparams preset_arcade;
    preset_arcade.acceleration = 1400.0f;
    preset_arcade.deceleration = 1400.0f;
    preset_arcade.turn_strength = 3.0f;
    preset_arcade.directional_acceleration = 1.0f;
    preset_arcade.rotation_halflife = 0.15;
    preset_arcade.acceleration_halflife = 0.05f;
    preset_arcade.deceleration_halflife = 0.05f;
    preset_arcade.acceleration_compensation = 1.0f;
    preset_arcade.deceleration_compensation = 1.0f;
    preset_arcade.rotation_double_spring = false;
    
    movementparams preset_smooth;
    preset_smooth.acceleration = 1200.0f;
    preset_smooth.deceleration = 1200.0f;
    preset_smooth.turn_strength = 0.0f;
    preset_smooth.directional_acceleration = 0.0f;
    preset_smooth.rotation_halflife = 0.15;
    preset_smooth.acceleration_halflife = 0.2f;
    preset_smooth.deceleration_halflife = 0.2f;
    preset_smooth.acceleration_compensation = 1.0f;
    preset_smooth.deceleration_compensation = 1.0f;
    
    // Init Window
    
    //const int screenWidth = 800;
    //const int screenHeight = 600;
    const int screenWidth = 1280;
    const int screenHeight = 720;

    SetConfigFlags(FLAG_VSYNC_HINT);
    SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(screenWidth, screenHeight, "Movement Model");
    SetTargetFPS(60);
    
    float dt = 1.0f / 60.0f;
    // bool draw_rotation = false;
    bool draw_rotation = true;
    bool draw_vel_imm = true;
    bool draw_history = true;
    bool draw_prediction = true;
    bool draw_graphs = true;
    bool draw_gamepad = true;

    movementstate state;
    movementparams params = preset_realistic;
    
    float forward_speed = 300.0f;    // pixels/second
    float side_speed = 250.0f;       // pixels/second
    float backward_speed = 200.0f;   // pixels/second

    float desired_rot = 0.0f;
    state.pos = vec2(screenWidth / 2, screenHeight / 2);

    memset(pos_future, 0, sizeof(vec2) * HISTORY_NUM);
    memset(pos_history, 0, sizeof(vec2) * HISTORY_NUM);
    memset(vel_history, 0, sizeof(vec2) * HISTORY_NUM);
    memset(vel_imm_history, 0, sizeof(vec2) * HISTORY_NUM);
    memset(acc_history, 0, sizeof(vec2) * HISTORY_NUM);
    memset(rot_history, 0, sizeof(float) * HISTORY_NUM);
    memset(ang_history, 0, sizeof(float) * HISTORY_NUM);

    // Update
    
    auto update_func = [&]()
    {
        // Process left stick
        
        vec2 left_stick = vec2();
        bool left_stick_active = false;
        vec2 left_stick_dir = vec2();

        vec2 keyboard_left = vec2(
            IsKeyDown(KEY_A) ? -1.0 : IsKeyDown(KEY_D) ? +1.0f : 0.0f,
            IsKeyDown(KEY_W) ? -1.0 : IsKeyDown(KEY_S) ? +1.0f : 0.0f);
        
        if (length(keyboard_left) > 1e-8f)
        {
            left_stick_dir = normalize(keyboard_left);
            left_stick_active = true;
            left_stick = left_stick_dir;
        }
        else
        {
            vec2 left_stick_raw = vec2(
                GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_X),
                GetGamepadAxisMovement(0, GAMEPAD_AXIS_LEFT_Y));
            
            float left_stick_raw_length = min(length(left_stick_raw), 1.0f);
            
            float deadzone = 0.2;
            if (left_stick_raw_length > deadzone)
            {
                left_stick_active = true;
                left_stick_dir = normalize(left_stick_raw);
                left_stick = left_stick_dir * powf((left_stick_raw_length - deadzone) / (1.0 - deadzone), 2.0f);
            }
        }        
        
        // Process right stick
        
        vec2 right_stick = vec2();
        bool right_stick_active = false;
        vec2 right_stick_dir = vec2();

        vec2 keyboard_right = vec2(
            IsKeyDown(KEY_LEFT) ? -1.0 : IsKeyDown(KEY_RIGHT) ? +1.0f : 0.0f,
            IsKeyDown(KEY_UP) ? -1.0 : IsKeyDown(KEY_DOWN) ? +1.0f : 0.0f);
        
        if (length(keyboard_right) > 1e-8f)
        {
            right_stick_dir = normalize(keyboard_right);
            right_stick_active = true;
            right_stick = right_stick_dir;
        }
        else
        {
            vec2 right_stick_raw = vec2(
                GetGamepadAxisMovement(0, GAMEPAD_AXIS_RIGHT_X),
                GetGamepadAxisMovement(0, GAMEPAD_AXIS_RIGHT_Y));
            
            float right_stick_raw_length = min(length(right_stick_raw), 1.0f);
            
            float deadzone = 0.2;
            if (right_stick_raw_length > deadzone)
            {
                right_stick_active = true;
                right_stick_dir = normalize(right_stick_raw);
                right_stick = right_stick_dir * powf((right_stick_raw_length - deadzone) / (1.0 - deadzone), 2.0f);
            }
        }
        
        // Update desired vel and rot
        
        if (right_stick_active)
        {
            desired_rot = atan2(right_stick.x, right_stick.y);
        }
        else if (left_stick_active)
        {
            desired_rot = atan2(left_stick.x, left_stick.y);
        }
        
        // TODO: Left and right trigger
        
        vec2 local_left_stick = unrotate(desired_rot, left_stick);
        
        vec2 desired_vel = left_stick * (
            forward_speed * max(+local_left_stick.y, 0.0f) +
            backward_speed * max(-local_left_stick.y, 0.0f) +
            side_speed * fabs(local_left_stick.x));
        
        // Update Movement Model
        
        // update_movement(state, desired_vel, dt, params);
        update_movement(state, desired_vel, desired_rot, dt, params);
        
        // Clamp to screen
        
        if (state.pos.x < 0 || state.pos.x > screenWidth ||
            state.pos.y < 0 || state.pos.y > screenHeight)
        {
            state.pos.x = clamp(state.pos.x, 0, screenWidth);
            state.pos.y = clamp(state.pos.y, 0, screenHeight);
            state.vel = vec2();
            state.acc = vec2();
            state.vel_imm = vec2();
        }

        // Predict Future
        
        movementstate future = state;
        for (int i = 0; i < HISTORY_NUM; i++)
        {
            pos_future[i] = future.pos;
            rot_future[i] = future.rot;
            // update_movement(future, desired_vel, dt, params);
            update_movement(future, desired_vel, desired_rot, dt, params);
        }

        // Update Histories
        
        push_history(pos_history, state.pos);
        push_history(vel_history, state.vel);
        push_history(vel_imm_history, state.vel_imm);
        push_history(acc_history, (state.vel - vel_history[HISTORY_NUM - 2]) / dt);
        push_history(rot_history, state.rot);
        push_history(ang_history, state.ang);
        
        // Draw
        
        BeginDrawing();
        
            ClearBackground(RAYWHITE);
            
            // Draw Character
            
            DrawCircleV((Vector2){ state.pos.x, state.pos.y }, 5, BLUE);                
            DrawCircleLines(state.pos.x, state.pos.y, 15, BLUE);     
            
            if (draw_rotation)
            {
                DrawLineV(
                    (Vector2){ state.pos.x, state.pos.y }, 
                    (Vector2){ 
                        state.pos.x + 15 * sin(state.rot), 
                        state.pos.y + 15 * cos(state.rot) }, BLUE);
            }
            
            // Draw Future
            
            if (draw_prediction)
            {
                for (int i = 0; i < HISTORY_NUM; i += 4)
                {
                    if (i == 0) { continue; }
                    
                    Color faded = Fade(SKYBLUE, 1.0f - ((float)i) / HISTORY_NUM);
                    
                    float radius = 3 * (1.0f - ((float)i) / HISTORY_NUM);
                    DrawCircleV((Vector2){ pos_future[i].x, pos_future[i].y }, radius, faded);            
                    
                    if (draw_rotation)
                    {
                        DrawLineV(
                            (Vector2){ pos_future[i].x, pos_future[i].y }, 
                            (Vector2){ 
                                pos_future[i].x + 3 * radius * sin(rot_future[i]), 
                                pos_future[i].y + 3 * radius * cos(rot_future[i]) }, faded);
                    }
                }
            }
            
            // Draw Trail
            
            if (draw_history)
            {
                for (int i = 0; i < HISTORY_NUM; i += 4)
                {
                    if (i == 0) { continue; }
                    
                    Color faded = Fade(BLUE, ((float)i) / HISTORY_NUM);
                    
                    float radius = 3 * (((float)i) / HISTORY_NUM);
                    DrawCircleV((Vector2){ pos_history[i].x, pos_history[i].y }, radius, faded);            
                    
                    if (draw_rotation)
                    {
                        DrawLineV(
                            (Vector2){ pos_history[i].x, pos_history[i].y }, 
                            (Vector2){ 
                                pos_history[i].x + 3 * radius * sin(rot_history[i]), 
                                pos_history[i].y + 3 * radius * cos(rot_history[i]) }, faded);
                    }
                }
            }

            // Draw Preset Buttons
            
            if (GuiButton((Rectangle){ 20, 20, 125, 20 }, "Preset - Realistic")) { params = preset_realistic; }
            if (GuiButton((Rectangle){ 20, 50, 125, 20 }, "Preset - Icy")) { params = preset_icy; }
            if (GuiButton((Rectangle){ 20, 80, 125, 20 }, "Preset - Arcade")) { params = preset_arcade; }
            if (GuiButton((Rectangle){ 20, 110, 125, 20 }, "Preset - Smooth")) { params = preset_smooth; }

            // Draw UI
            
            GuiSliderBar((Rectangle){ screenWidth - 170, 20, 100, 20 }, "forward speed", TextFormat("%5.2f", forward_speed), &forward_speed, 0.0f, 500.0f);
            GuiSliderBar((Rectangle){ screenWidth - 170, 50, 100, 20 }, "side speed", TextFormat("%5.2f", side_speed), &side_speed, 0.0f, 500.0f);
            GuiSliderBar((Rectangle){ screenWidth - 170, 80, 100, 20 }, "backward speed", TextFormat("%5.2f", backward_speed), &backward_speed, 0.0f, 500.0f);
            GuiSliderBar((Rectangle){ screenWidth - 170, 110, 100, 20 }, "acceleration", TextFormat("%5.2f", params.acceleration), &params.acceleration, 0.0f, 2000.0f);
            GuiSliderBar((Rectangle){ screenWidth - 170, 140, 100, 20 }, "deceleration", TextFormat("%5.2f", params.deceleration), &params.deceleration, 0.0f, 2000.0f);
            GuiSliderBar((Rectangle){ screenWidth - 170, 170, 100, 20 }, "directional acceleration", TextFormat("%5.2f", params.directional_acceleration), &params.directional_acceleration, 0.0f, 1.0f);
            GuiSliderBar((Rectangle){ screenWidth - 170, 200, 100, 20 }, "turn strength", TextFormat("%5.2f", params.turn_strength), &params.turn_strength, 0.0f, 10.0f);
            GuiSliderBar((Rectangle){ screenWidth - 170, 230, 100, 20 }, "acceleration halflife", TextFormat("%5.2f", params.acceleration_halflife), &params.acceleration_halflife, 0.0f, 0.4f);
            GuiSliderBar((Rectangle){ screenWidth - 170, 260, 100, 20 }, "deceleration halflife", TextFormat("%5.2f", params.deceleration_halflife), &params.deceleration_halflife, 0.0f, 0.4f);
            GuiSliderBar((Rectangle){ screenWidth - 170, 290, 100, 20 }, "acceleration compensation", TextFormat("%5.2f", params.acceleration_compensation), &params.acceleration_compensation, 0.0f, 1.0f);
            GuiSliderBar((Rectangle){ screenWidth - 170, 320, 100, 20 }, "deceleration compensation", TextFormat("%5.2f", params.deceleration_compensation), &params.deceleration_compensation, 0.0f, 1.0f);
            GuiSliderBar((Rectangle){ screenWidth - 170, 350, 100, 20 }, "rotation halflife", TextFormat("%5.2f", params.rotation_halflife), &params.rotation_halflife, 0.0f, 0.5f);
            GuiCheckBox((Rectangle){ screenWidth - 190, 380, 20, 20 }, "rotation double spring", &params.rotation_double_spring);
            
            GuiCheckBox((Rectangle){ screenWidth - 250, 420, 20, 20 }, "draw history", &draw_history);
            GuiCheckBox((Rectangle){ screenWidth - 250, 450, 20, 20 }, "draw prediction", &draw_prediction);
            
            GuiCheckBox((Rectangle){ screenWidth - 120, 420, 20, 20 }, "draw graphs", &draw_graphs);
            GuiCheckBox((Rectangle){ screenWidth - 120, 450, 20, 20 }, "draw gamepad", &draw_gamepad);
            
            // Draw History
            
            if (draw_graphs)
            {
                GuiGroupBox((Rectangle){ 20, screenHeight - 170, 200, 150 }, "velocity");
                DrawHistoryGraph(vel_history, (Rectangle){ 20, screenHeight - 170, 200, 150 }, 0.0, 325.0, DARKGREEN);
                if (draw_vel_imm)
                {
                    DrawHistoryGraph(vel_imm_history, (Rectangle){ 20, screenHeight - 170, 200, 150 }, 0.0, 325.0, BEIGE);                
                }
                
                GuiGroupBox((Rectangle){ 240, screenHeight - 170, 200, 150 }, "acceleration");
                DrawHistoryGraph(acc_history, (Rectangle){ 240, screenHeight - 170, 200, 150 }, 0.0, 1000.0, DARKGREEN);
                
                if (draw_rotation)
                {
                    GuiGroupBox((Rectangle){ 460, screenHeight - 170, 200, 150 }, "angular velocity");
                    DrawHistoryGraph(ang_history, (Rectangle){ 460, screenHeight - 170, 200, 150 }, 0.0, 4 * M_PI, DARKGREEN);                
                }  
            }
            
            // Draw Gamepad
            
            if (draw_gamepad)
            {
                Vector2 gamepadLeftPosition = { screenWidth - 70, screenHeight - 140};
                Vector2 gamepadLeftStickPosition = {gamepadLeftPosition.x + left_stick.x * 25, gamepadLeftPosition.y + left_stick.y * 25};
                DrawCircleLines(gamepadLeftPosition.x, gamepadLeftPosition.y, 25, DARKPURPLE);
                DrawCircleV(gamepadLeftPosition, 3, DARKPURPLE);                
                DrawCircleV(gamepadLeftStickPosition, 3, DARKPURPLE);                
                DrawLineV(gamepadLeftPosition, gamepadLeftStickPosition, DARKPURPLE);
                
                Vector2 gamepadRightPosition = { screenWidth - 70, screenHeight - 70};
                Vector2 gamepadRightStickPosition = {gamepadRightPosition.x + right_stick.x * 25, gamepadRightPosition.y + right_stick.y * 25};
                DrawCircleLines(gamepadRightPosition.x, gamepadRightPosition.y, 25, DARKPURPLE);
                DrawCircleV(gamepadRightPosition, 3, DARKPURPLE);                
                DrawCircleV(gamepadRightStickPosition, 3, DARKPURPLE);                
                DrawLineV(gamepadRightPosition, gamepadRightStickPosition, DARKPURPLE);
            }
            
        EndDrawing();  
    };

#if defined(PLATFORM_WEB)
    std::function<void()> u{update_func};
    emscripten_set_main_loop_arg(update_callback, &u, 0, 1);
#else
    while (!WindowShouldClose())
    {
        update_func();
    }
#endif

    CloseWindow();

    return 0;
}
