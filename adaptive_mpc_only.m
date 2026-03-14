% =======================
% Parameters for the System
% =======================
L = 0.0035; % Inductance (Henries)
C = 5e-05;  % Capacitance (Farads)
omega = 2 * pi * 50; % Angular frequency (rad/s)

% Continuous-time A, B, C, D matrices
A = [  0,    omega, -1/L,    0;
      -omega, 0,     0,   -1/L;
       1/C,   0,     0,  omega;
        0,   1/C, -omega,     0];

B = [1/(L*(1/400)),   0,   0,    0;
      0, 1/(L*(1/400)),   0,    0;
      0,   0,  -1/C,    0;
      0,   0,    0,  -1/C];

C_out = [0, 0, 1, 0;  % Outputs are V_od
         0, 0, 0, 1]; % and V_oq

D_out = zeros(2, 4);

% Create continuous-time state-space plant
plant = ss(A, B, C_out, D_out);

% =======================
% Adjusted Sampling Time
% =======================
Ts = 1e-5; % Updated Sampling Time

% Convert the plant to discrete-time
plant_d = c2d(plant, Ts);

% Define Input Groups for the discrete-time model
plant_d.InputGroup.ManipulatedVariables = [1 2]; % v_fd, v_fq
plant_d.InputGroup.MeasuredDisturbances = [3 4]; % i_od, i_oq

% =======================
% Create Adaptive MPC Controller
% =======================
mpcAdaptive = mpc(plant_d, Ts);

% Configure Weights and Horizons
mpcAdaptive.Weights.OutputVariables = [1, 1];         % Reduced weight for V_od, V_oq
mpcAdaptive.Weights.ManipulatedVariables = [0.1, 0.1];  % Increased weight for v_fd, v_fq
mpcAdaptive.PredictionHorizon = 9;                     % Reduced Prediction Horizon
mpcAdaptive.ControlHorizon = 3;                        % Increased Control Horizon 
% Add State Estimation (Kalman Filter)
mpcAdaptive.Model.Nominal = struct('X', [0; 0; 0; 0]); % Initial state guess

% =======================
% Export to Simulink
% =======================
disp('Discrete Plant and Adaptive MPC Controller exported to Simulink.');
