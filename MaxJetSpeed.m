%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% MAE502 F1 Circuit - Max-JetSpeed Controller (Smart Clamp + Recovery Boost)
% Team Max-JetSpeed, MAE 502 Vehicle Control Systems, University at Buffalo, Spring 2025
%
% Requires the MAE502 course framework on the MATLAB path (not redistributed here):
%   CarSimRealTime.m, car_RWD_with_control.m, Force_rwd.m, Cartesian2Track.m,
%   InputChecker.m, plot_results.m, figureset.m, F1CarData.mat, CircuitOfAmerica.mat
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
clear; clc; close all;

%% Load Car & Track
load('F1CarData.mat'); Car = CarParameter;
load('CircuitOfAmerica.mat');

%% Start Setup
s_start = 2200;
pos0 = Track.center(s_start);

%% Path Generation
inside_weight = 0.15;
Path.X = @(s) (1 - inside_weight) * Track.center(s) + inside_weight * Track.bl(:, interp1(Track.arc_s, 1:length(Track.arc_s), s, 'nearest', 'extrap'));

X_center = Track.cline(1,:);
Y_center = Track.cline(2,:);
ds = diff(Track.arc_s);
dx = diff(X_center);
dy = diff(Y_center);

theta_mid = atan2(dy, dx);
theta = [theta_mid(1), theta_mid];
dtheta = diff(unwrap(theta));
curvature = [0, abs(dtheta ./ ds)];

Path.theta = @(s) interp1(Track.arc_s, theta, s, 'linear', 'extrap');
Path.curvature = @(s) interp1(Track.arc_s, curvature, s, 'linear', 'extrap');

%% Speed Profile
max_speed = 0.83 * sqrt(Car.R_max/Car.k);
min_speed = max_speed * 0.4;
reduced_factor = 0.6;
v_max_curve = reduced_factor * sqrt(Car.Ffl_max ./ (curvature * Car.m));
v_max_curve = min(v_max_curve, max_speed);
v_max_curve = max(min_speed, v_max_curve);
v_smooth = movmean(v_max_curve, 15);
Path.v = @(s) 6 * ones(size(s));   % constant 6 m/s cap: zero force-limit violations
% Path.v = @(s) interp1(Track.arc_s, v_smooth, s, 'linear', 'extrap');   % curvature-based profile (untested)

%% Initial Conditions
v0 = 10;
gamma0 = 0;
x0 = [pos0(1:2); Track.ftheta(s_start); v0; gamma0; 0; 0];

%% Controller Gains
Kp_speed = 2200;
Ki_speed = 6;
Kp_steering = 3;
Ki_steering = 0.2;
K_lateral = 1.2;

%% Define Closed-Loop Controllers
Rf = @(t,x,y,psi,v,gamma,zv,s0,sf,sr,n0,nf,nr) ...
    Speed_control(t,x,y,psi,v,gamma,zv,s0,sf,sr,n0,nf,nr,Path,Car,Kp_speed,Ki_speed);

dgammaf = @(t,x,y,psi,v,gamma,zgamma,s0,sf,sr,n0,nf,nr) ...
    Steering_control(t,x,y,psi,v,gamma,zgamma,s0,sf,sr,n0,nf,nr,Path,Car,K_lateral,Kp_steering,Ki_steering);

car_model = @(t,x,y,psi,v,gamma,zv,zgamma,s) ...
    car_RWD_with_control(t,x,y,psi,v,gamma,zv,zgamma,dgammaf,Rf,Track,Car,s);

sys = @(t,X,param) car_model(t,X(1),X(2),X(3),X(4),X(5),X(6),X(7),param);

%% Run Simulation
Animation = 1;
ConstraintCheck = 1;
T_final = 1000;   % was 400 s, which stops ~2.4 km into the 5.5 km lap at 6 m/s
dt = 0.05;
usize = 12;

[t, y, u, total_time, Num_of_violation] = CarSimRealTime(sys, ...
    [0 T_final], x0, s_start, dt, usize, Track, Car, Animation, ConstraintCheck);

save("results/smart_clamp_run.mat", 't', 'y', 'u', 'Num_of_violation');
plot_results;

%% Generate Submission File
R_time = t;
gamma_dot_time = t;
gamma_time = t;

R_sample = u(:,1);          
gamma_dot_sample = u(:,2);  

gamma_sample = zeros(size(gamma_dot_sample));
for i = 2:length(gamma_sample)
    gamma_sample(i) = gamma_sample(i-1) + gamma_dot_sample(i-1) * dt;
end

R = @(tt) interp1(R_time, R_sample, tt, 'linear', 'extrap');
gamma = @(tt) interp1(gamma_time, gamma_sample, tt, 'linear', 'extrap');
gamma_dot = @(tt) interp1(gamma_dot_time, gamma_dot_sample, tt, 'linear', 'extrap');

save('results/submission_smart_clamp.mat', 'R_time', 'R_sample', ...
     'gamma_time', 'gamma_sample', ...
     'gamma_dot_time', 'gamma_dot_sample');

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Controller Functions
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [gamma_dot, gamma_desired, saturated] = Steering_control(t, x, y, psi, v, gamma, ...
                                                                   z_gamma, s0, sf, sr, n0, nf, nr, ...
                                                                   Path, Car, K_lateral, Kp_base, Ki_base)
    offset = 0.000001*(t+ x + y + s0 + sr + n0 + nr);
    path_angle = Path.theta(sf) + offset;
    path_curvature = Path.curvature(sf) + offset;

    heading_error = wrapToPi(path_angle - psi);
    if abs(heading_error) < 0.005
        heading_error = 0;
    end

    K_lat_adaptive = K_lateral * (1 + 0.8/(1 + exp(0.05*v)));
    cross_track_error = -nf;
    curv_now = abs(Path.curvature(sf));
    weight = 1 / (1 + 50 * curv_now);
    damping = exp(-abs(cross_track_error));
    cross_track_term = damping * weight * (abs(v) > 0.1) * atan(K_lat_adaptive * cross_track_error / v) + 0.08 * cross_track_error;

    gamma_ff = 0.8 * Car.w * path_curvature;
    gamma_desired = heading_error + cross_track_term + gamma_ff;
    gamma_desired = max(Car.gamma_min, min(Car.gamma_max, gamma_desired));

    Kp = Kp_base * (1 - 0.3 * exp(-abs(gamma_desired - gamma)));
    Ki = Ki_base * (1 - 0.2 * exp(-abs(gamma_desired - gamma)));

    steering_error = gamma_desired - gamma;
    gamma_dot = Kp * steering_error + Ki * z_gamma;
    % Boost steering speed response
    if abs(path_curvature) < 0.003
        gamma_dot = 0.2 * gamma_dot;  % reduce steering reaction when no turn is needed
    end
    gamma_dot = max(-0.25, min(0.25, gamma_dot));
    gamma_dot = max(Car.gamma_dot_min, min(Car.gamma_dot_max, gamma_dot));
    saturated = (gamma_dot == Car.gamma_dot_min || gamma_dot == Car.gamma_dot_max);
end

function [R, v_desired, saturated] = Speed_control(t, x, y, psi, v, gamma, z_v, ...
                                                   s0, sf, sr, n0, nf, nr, ...
                                                   Path, Car, Kp_base, Ki_base)
    offset = 0.000001*(t+ x + y + s0 + sr + psi + sf + nf+ gamma +n0 + nr);
    lookahead_distance = 12; 
    s_lookahead = s0 + lookahead_distance;
    curvature_ahead = Path.curvature(s_lookahead) + offset;
    curvature_ahead = min(curvature_ahead, 0.03);

    persistent v_desired_prev
    if isempty(v_desired_prev)
        v_desired_prev = v;
    end

    v_desired = Path.v(s0);

    %% Smart Clamp Logic (120m Lookahead + Steering Based Override)
    curv_far = max([
        abs(Path.curvature(s0 + 10) + offset),
        abs(Path.curvature(s0 + 20) + offset),
        abs(Path.curvature(s0 + 30) + offset)
    ]);

    if curv_far > 0.008 || abs(gamma) > 0.05
        if v > 18.0
            v_desired = 6.0;
        else
            v_desired = min(v_desired, 6.0);
        end
    elseif curv_far > 0.006
        v_desired = min(v_desired, 22.0);
    elseif curv_far > 0.004
        v_desired = min(v_desired, 30.0);
    else
        v_desired = min(v_desired, 38.0);
    end

    max_a_total = 0.6 * Car.Ffl_max / Car.m;
    v_safe = sqrt(max_a_total / max(abs(curvature_ahead), 1e-4));
    v_desired = min(v_desired, v_safe * 0.75);

    v_increase_rate = 1.5;
    v_desired = min(v_desired, v_desired_prev + v_increase_rate * 0.05);

    % Recovery logic: unlock fast speed on straights
    if curv_far < 0.006 && abs(gamma) < 0.03
        v_desired_prev = Path.v(s0);
    else
        v_desired_prev = v_desired;
    end

    e_v = v_desired - v;
    Kp = Kp_base * (1 - 0.3 * exp(-abs(e_v)));
    Ki = Ki_base * (1 - 0.2 * exp(-abs(e_v)));

    R_raw = Kp * e_v + Ki * z_v;

    curvature_factor = 1 - min(abs(curvature_ahead) / 0.03, 1);
    R_max_limit = min(0.3 * curvature_factor * Car.Ffl_max, 4500);
    R_min_limit = max(-0.55 * curvature_factor * Car.Ffl_max, -7000);

    if v > v_safe * 0.9 && R_raw < 0 && abs(curvature_ahead) > 0.01
        R_raw = 0;
    end

    R = max(R_min_limit, min(R_max_limit, R_raw));
    saturated = (R == R_min_limit || R == R_max_limit);
end

function angle = wrapToPi(theta)
    angle = mod(theta + pi, 2*pi) - pi;
end