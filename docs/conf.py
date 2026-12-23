# Configuration file for the Sphinx documentation builder.
#
# For the full list of built-in configuration values, see the documentation:
# https://www.sphinx-doc.org/en/master/usage/configuration.html

# -- Project information -----------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#project-information

project = 'PlusLib'
copyright = '2024, Liam Teale and LemLib contributors; PlusLib contributors'
author = 'PlusLib contributors, based on LemLib by Liam Teale and contributors'

from pathlib import Path
import re
release = re.search(r'^VERSION:=(\S+)', (Path(__file__).resolve().parents[1] / 'Makefile').read_text(), re.MULTILINE).group(1)
version = release

# -- General configuration ---------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#general-configuration

extensions = [
    'breathe',
    'myst_parser',
    'sphinx_copybutton',
    'sphinx.ext.autosectionlabel',
    'sphinx.ext.todo',
]

templates_path = []
autosectionlabel_prefix_document = True
exclude_patterns = ['_build', 'xml', 'html', 'latex', 'Thumbs.db', '.DS_Store']



# -- Options for HTML output -------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#options-for-html-output

html_theme = "furo"

html_theme_options = {
    "source_repository": "https://github.com/Offbrand-Window/PlusLib/",
    "source_branch": "main",
    "source_directory": "docs/",

    "light_css_variables": {
        "color-brand-primary": "#00C852",
        "color-brand-content": "#00C852",
    },

    "dark_css_variables": {
        "color-brand-primary": "#00C852",
        "color-brand-content": "#00C852",

    },
}

html_static_path = []
html_baseurl = 'https://offbrand-window.github.io/PlusLib/'


breathe_projects = {"LemLib": "xml/"}

breathe_default_project = "LemLib"

myst_enable_extensions = [
    "amsmath",
    "attrs_inline",
    "colon_fence",
    "deflist",
    "dollarmath",
    "fieldlist",
    "html_admonition",
    "html_image",
    "linkify",
    "replacements",
    "smartquotes",
    "strikethrough",
    "substitution",
    "tasklist",
]
