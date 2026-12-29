% -------------------------------------------------------------------------
% 作业自写：GNSS速度观测更新
% 公式依据：课程讲义 Part 7 - GNSS/INS松组合算法设计
% 第2.3节 GNSS速度观测方程
%
% 输入：
%   navstate  当前INS导航状态
%   gnssdata  已重排后的GNSS数据，速度在8:10，速度STD在11:13
%   kf        卡尔曼滤波状态
%   antlever  GNSS天线杆臂，载体系，单位m
%   thisimu   当前时刻IMU增量
%   dt        IMU采样间隔，单位s
% 输出：
%   kf        完成速度量测更新后的滤波状态
% -------------------------------------------------------------------------
function kf = GNSSVelUpdate(navstate, gnssdata, kf, antlever, thisimu, dt)

    param = Param();

    % 速度标准差过大时，认为该历元速度观测不可靠
    gnssvelstd = gnssdata(11:13, 1);
    if gnssvelstd(1, 1) > 0.5 || gnssvelstd(2, 1) > 0.5 || gnssvelstd(3, 1) > 0.5
        disp(['WARNING: Abandon gnss velocity measurement at: ', num2str(gnssdata(1, 1))]);
        return;
    end

    %% 1. 计算导航系和载体系角速度
    lat = navstate.pos(1);
    h = navstate.pos(3);
    vel = navstate.vel;

    % 地球自转角速度在n系投影
    wie_n = [param.WGS84_WIE * cos(lat);
             0;
            -param.WGS84_WIE * sin(lat)];

    % 导航系相对地球的转动角速度
    wen_n = [ vel(2) / (navstate.Rn + h);
             -vel(1) / (navstate.Rm + h);
             -vel(2) * tan(lat) / (navstate.Rn + h)];

    % 讲义中的 omega_in = omega_ie + omega_en
    win_n = wie_n + wen_n;

    % 陀螺角速度。IMU第2-4列是角增量，需要除以dt
    wib_b = thisimu(2:4, 1) / dt;

    %% 2. 由IMU速度推算天线速度
    % 讲义式：
    % v_G = v_I - (win x) * C_b^n * l - C_b^n * (l x w_ib)
    lever_n = navstate.cbn * antlever;
    vel_ant = navstate.vel ...
            - skew(win_n) * lever_n ...
            - navstate.cbn * (skew(antlever) * wib_b);

    %% 3. 构造观测向量、观测矩阵和噪声矩阵
    % 观测向量：INS推算天线速度 - GNSS速度
    Z = vel_ant - gnssdata(8:10, 1);

    % R = diag(速度STD的平方)
    R = diag(power(gnssvelstd, 2));

    % 21维误差状态：位置、速度、姿态、陀螺零偏、加表零偏、陀螺比例因子、加表比例因子
    H = zeros(3, kf.RANK);

    % 速度误差对应第4-6维
    H(1:3, 4:6) = eye(3);

    % 姿态误差对应第7-9维
    % Hv3 = -(win x)(C l x) - [C (l x w_ib) x]
    H(1:3, 7:9) = -skew(win_n) * skew(lever_n) ...
                  - skew(navstate.cbn * (skew(antlever) * wib_b));

    % 陀螺零偏对应第10-12维
    % -(C_b^n * l x)
    H(1:3, 10:12) = -navstate.cbn * skew(antlever);

    % 陀螺比例因子对应第16-18维
    % -C_b^n (l x) diag(w_ib)
    H(1:3, 16:18) = -navstate.cbn * skew(antlever) * diag(wib_b);

    %% 4. 卡尔曼量测更新
    K = kf.P * H' / (H * kf.P * H' + R);
    kf.x = kf.x + K * (Z - H * kf.x);
    kf.P = (eye(kf.RANK) - K * H) * kf.P * (eye(kf.RANK) - K * H)' + K * R * K';
end
