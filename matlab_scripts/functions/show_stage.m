function res = show_stage(ROBOT, q, T_base, Q_lim, opts, label)
%SHOW_STAGE Analyse one configuration, draw it and optionally save the figure.
%   res = SHOW_STAGE(ROBOT, q, T_base, Q_lim, opts, label) calls
%   ANALYZE_CONFIGURATION and DRAW_CONFIGURATION in the current figure. If
%   opts.save_dir is not empty, the figure is also saved there as
%   '<stage number>_<label>.png'.
    res = analyze_configuration(ROBOT, q, T_base, Q_lim, label);
    draw_configuration(ROBOT, q, T_base, res, opts);
    title(sprintf('%s\nbase translational manipulability w_t = %.4g', label, res.w_base), ...
        'Interpreter', 'none');
    drawnow;

    if isfield(opts, 'save_dir') && ~isempty(opts.save_dir)
        fig = gcf;
        k = 1;
        if isappdata(fig, 'bme_stage')
            k = getappdata(fig, 'bme_stage') + 1;
        end
        setappdata(fig, 'bme_stage', k);
        if ~isfolder(opts.save_dir)
            mkdir(opts.save_dir);
        end
        slug = regexprep(lower(label), '[^a-z0-9]+', '_');
        slug = regexprep(slug, '^_+|_+$', '');
        file = fullfile(opts.save_dir, sprintf('%02d_%s.png', k, slug));
        exportgraphics(fig, file, 'Resolution', 150);
        fprintf('  saved %s\n', file);
    end
end
