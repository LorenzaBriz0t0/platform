function plot_poles(input_json, output_directory)
% Save editable MATLAB pole maps and a report image from saved solver poles.
data = jsondecode(input_json);
fig = figure("Visible", "off", "Color", "white", "Theme", "light", "Position", [100 100 1400 900]);
cleanup = onCleanup(@() close(fig));
layout = tiledlayout(fig, 2, 2, "TileSpacing", "compact", "Padding", "compact");
title(layout, "Rigid-body poles at trimmed glide", "FontWeight", "bold");
solvers = ["AVL", "MATLAB"];
colors = [0 0.4470 0.7410; 0.8500 0.3250 0.0980];
for solver_index = 1:2
    matching = data.series(strcmp({data.series.solver}, solvers(solver_index)));
    all_real = [];
    all_imag = [];
    for item = 1:numel(matching)
        all_real = [all_real, [matching(item).poles.real]]; %#ok<AGROW>
        all_imag = [all_imag, [matching(item).poles.imag]]; %#ok<AGROW>
    end
    ordered = sort(abs(all_real));
    if isempty(ordered)
        slow_limit = 1;
    else
        slow_limit = max(0.01, ordered(min(4, numel(ordered))) * 1.3);
    end
    for view = 1:2
        ax = nexttile(layout, (view - 1) * 2 + solver_index);
        hold(ax, "on");
        xline(ax, 0, ":", "Color", [0.35 0.35 0.35], "HandleVisibility", "off");
        yline(ax, 0, ":", "Color", [0.35 0.35 0.35], "HandleVisibility", "off");
        for item = 1:numel(matching)
            series = matching(item);
            winner = strcmp(series.label, "Winner");
            markers = ["o", "x"];
            plot(ax, [series.poles.real], [series.poles.imag], markers(winner + 1), ...
                "Color", colors(winner + 1, :), "MarkerSize", 9, "LineWidth", 1.8, ...
                "DisplayName", series.label);
        end
        grid(ax, "on");
        box(ax, "on");
        ax.FontName = "Helvetica";
        ax.FontSize = 11;
        xlabel(ax, "Real part (s^{-1})");
        ylabel(ax, "Imaginary part (rad/s)");
        if view == 1
            title(ax, solvers(solver_index) + " — all poles");
            if ~isempty(all_real)
                left = min([all_real, 0]);
                right = max([all_real, 0]);
                margin = max(0.01, (right - left) * 0.05);
                xlim(ax, [left - margin, right + margin]);
                imag_limit = max(0.01, max(abs(all_imag)) * 1.2);
                ylim(ax, [-imag_limit imag_limit]);
            end
        else
            title(ax, solvers(solver_index) + " — near the imaginary axis");
            xlim(ax, [-slow_limit slow_limit * 0.15]);
            slow_imag = [];
            for item = 1:numel(matching)
                real_parts = [matching(item).poles.real];
                imag_parts = [matching(item).poles.imag];
                slow_imag = [slow_imag, imag_parts(abs(real_parts) <= slow_limit)]; %#ok<AGROW>
            end
            if ~isempty(slow_imag)
                imag_limit = max(0.01, max(abs(slow_imag)) * 1.2);
                ylim(ax, [-imag_limit imag_limit]);
            end
        end
        if ~isempty(matching)
            legend(ax, "Location", "best");
        else
            text(ax, 0.5, 0.5, "No saved poles available", ...
                "Units", "normalized", "HorizontalAlignment", "center");
        end
    end
end
exportgraphics(fig, fullfile(output_directory, "poles.png"), "Resolution", 160);
savefig(fig, fullfile(output_directory, "poles.fig"));
end
