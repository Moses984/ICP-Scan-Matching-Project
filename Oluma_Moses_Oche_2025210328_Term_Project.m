%% Term Project (Intelligent Robots and Application for Smart Factory)
%% Name: Oluma Moses Oche'
%% Student ID: 2025210328
%% Date: June 2025

% ICP Algorithm adapted from:
% - Besl, P. J., & McKay, N. D. (1992). A method for registration of 3-D shapes. IEEE Transactions on Pattern Analysis and Machine Intelligence, 14(2), 239–256.
% - MATLAB ICP structure inspired by community examples and academic teaching materials


clc; clear all; close all; 

%% Data loading (Comment/Uncomment to select scan data)
% scanData1
% load('scanData1.mat')
% 
% % scanData2
% load('scanData2.mat')
% 
%  scanData3
%  load('scanData3.mat')
% 
% % scanData4
 load('scanData4.mat')


%% Setup (do not modify)
% size of scan data
scanSize = size(refScan_range,2);

% angles (3 data points per 1 deg)
th = zeros(1,scanSize);
i = 1;
while 1
    th(i) = -120 + 0.36*(i-1);
    if i == scanSize
        break;
    else
        i = i + 1;
    end
end

% scan data in Cartesian coordinates
refScan_xy = zeros(2,scanSize);
curScan_xy = zeros(2,scanSize);
for i=1:scanSize
    curTh = th(i) * pi / 180;    
    refScan_xy(1,i) = refScan_range(i) * cos(curTh);
    refScan_xy(2,i) = refScan_range(i) * sin(curTh);
    curScan_xy(1,i) = curScan_range(i) * cos(curTh);
    curScan_xy(2,i) = curScan_range(i) * sin(curTh);
end


%% (TODO) Your scan matching algorithm

% Init

maxIterations = 100;
tolerance = 1e-6;

src = curScan_xy';
dst = refScan_xy';

prev_error = inf;

% Initialize total rotation matrix
totalR = eye(2);

% Initialize total translation vector
totalT = [0; 0];

for iter = 1:maxIterations
    % Step 1: Find nearest neighbors (Uses Knnsearch to match points)
    [indices, distances] = knnsearch(dst, src);

    % Step 2: Filter out any invalid matches
    valid = ~isnan(indices) & ~isnan(distances);
    src_valid = src(valid, :);
    dst_valid = dst(indices(valid), :);

    % Step 3: Compute centroids of matched points
    centroid_src = mean(src_valid);
    centroid_dst = mean(dst_valid);
    
    % Step 4: Centralize points by subtracting centroids
    src_centered = src_valid - centroid_src;
    dst_centered = dst_valid - centroid_dst;

    % Step 5: Compute covariance matrix and perform SVD
    H = src_centered' * dst_centered;
    [U, ~, V] = svd(H);

    % Step 6: Compute optimal rotation
    R = V * U';

    if det(R) < 0
        V(:, end) = -V(:, end);
        R = V * U';
    end

    % Step 7: Compute optimal translation
    T = centroid_dst' - R * centroid_src';

    % Step 8: Accumulate the transformations
    totalR = R * totalR;
    totalT = R * totalT + T;

    % Step 9: Apply transformation to source points
    src = (R * src')' + T';

    % Step 10: Check convergence based on mean error
    mean_error = mean(distances(valid));

    if abs(prev_error - mean_error) < tolerance
        break;
    end

    prev_error = mean_error;
end

% Compute and display RMS error and final iteration count
rms_error = sqrt(mean((distances(valid)).^2));
disp(['RMS Error: ', num2str(rms_error)]);

final_iteration_count = iter;
disp(['Final Iteration Count: ', num2str(final_iteration_count)]);

% Final transformation output
transX = totalT(1);
transY = totalT(2);
rotAngle = atan2(totalR(2, 1), totalR(1, 1));

disp('Transformation Rotation(radian): '), disp(rotAngle)
disp('Transformation Translation: '), disp(totalT)

%% Transformation (do not modify)
transScan_xy = zeros(2,scanSize);
rotMtx = [cos(rotAngle) -sin(rotAngle); sin(rotAngle) cos(rotAngle)];
for i=1:scanSize    
    temp = rotMtx * [curScan_xy(1,i) curScan_xy(2,i)]';
    transScan_xy(:,i) = temp + [transX transY]';   
end


%% Visualization (do not modify)
% 'transScan_xy'(green) which is the scan matching results should be maximally aligned to 'refScan_xy'(red).
figure,
hold on, box on
axis equal
plot(refScan_xy(1,:), refScan_xy(2,:) ,'r.')
plot(curScan_xy(1,:), curScan_xy(2,:) ,'b.')
plot(transScan_xy(1,:), transScan_xy(2,:) ,'g.')
xlabel('x (mm)')
ylabel('y (mm)')
legend('reference scan','current scan (Unaligned)','transformed current scan (Results)')

% Save figure with time stamp

timestamp = datestr(now, 'yyyymmdd_HHMMSS');
filename = sprintf('ICP_Result_scanData_%s.png', timestamp);
saveas(gcf, filename);