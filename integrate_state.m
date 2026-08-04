function state = integrate_state(state, state_dot, dt)

state.r = state.r + state_dot.r*dt;
state.v = state.v + state_dot.v*dt;

state.eta = state.eta + state_dot.eta*dt;
state.omega = state.omega + state_dot.omega*dt;

end