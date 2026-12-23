%% Task 08a. After step 05a and dynamics generation, initialize gains and simulate task08b_task_space_inverse_dynamics.

% Controller sample time in seconds
Ts = 0.001; 

% 1. Payload uncertainty
% The plant carries a payload that the nominal controller does not compensate.
mp_real = 1;         % Actual payload mass in kilograms
mp_hat = 0;     % Controller estimate of the payload mass in kilograms


% 2. Cartesian controller gains
% KP_task sets the Cartesian proportional gain.
% Larger gains reduce tracking error and increase motor torque demand.
KP_task = diag([400, 400, 400]); 

% KD_task sets the derivative gain.
% A critical-damping estimate is KD approximately equal to 2*sqrt(KP).
KD_task = diag([40, 40, 40]); 

% KI_task compensates for steady-state error caused by the unmodelled payload.
% Large integral gains can lead to windup or oscillations.
KI_task = diag([80, 80, 80]);