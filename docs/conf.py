import re
from pathlib import Path

from docutils import nodes
from sphinx import addnodes
from sphinx.domains.cpp import CPPDomain
from sphinx.transforms import SphinxTransform

# Configuration file for the Sphinx documentation builder.
#
# For the full list of built-in configuration values, see the documentation:
# https://www.sphinx-doc.org/en/master/usage/configuration.html

# -- Project information -----------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#project-information

project = 'PlusLib'
copyright = '2024, Liam Teale and LemLib contributors; PlusLib contributors'
author = 'PlusLib contributors, based on LemLib by Liam Teale and contributors'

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


breathe_projects = {"PlusLib": "xml/"}

breathe_default_project = "PlusLib"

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


# Breathe resolves real C++ declarations in the implementation namespace. Use
# the public alias in generated signatures, examples and index labels while
# retaining the real cross-reference targets and existing bookmark IDs.
def _public_api_text(text):
    text = re.sub(r"(?<![/\w-])LemLib\b", "PlusLib", text)
    return "pluslib" if text == "lemlib" else text.replace("lemlib::", "pluslib::")


class PublicNamespaceDisplay(SphinxTransform):
    # Run before Sphinx records index labels (850) and collects the TOC (880).
    default_priority = 830

    def apply(self):
        if not self.env.docname.startswith("api/"):
            return
        for desc in self.document.findall(addnodes.desc):
            if desc.get("domain") != "cpp":
                continue
            for signature in desc.findall(addnodes.desc_signature):
                if "_toc_name" in signature:
                    signature["_toc_name"] = _public_api_text(signature["_toc_name"])
            for block in desc.findall(nodes.literal_block):
                block.rawsource = _public_api_text(block.rawsource)
            for node in list(desc.findall(nodes.Text)):
                visible = _public_api_text(str(node))
                if visible != str(node):
                    node.parent.replace(node, nodes.Text(visible))
        for index in self.document.findall(addnodes.index):
            index["entries"] = [(kind, _public_api_text(label), *target)
                                for kind, label, *target in index["entries"]]


class PublicCPPDomain(CPPDomain):
    def get_objects(self):
        # The search index and intersphinx inventory share the same display
        # label; keep the inventory lookup key and URL anchor unchanged.
        for name, display, *target in super().get_objects():
            yield (name, _public_api_text(display), *target)


def _public_link_titles(app, doctree, docname):
    for ref in doctree.findall(nodes.reference):
        if ref.get("reftitle", "").startswith("lemlib::"):
            ref["reftitle"] = _public_api_text(ref["reftitle"])


def setup(app):
    app.add_domain(PublicCPPDomain, override=True)
    app.add_transform(PublicNamespaceDisplay)
    app.connect("doctree-resolved", _public_link_titles)
